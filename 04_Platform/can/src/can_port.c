/** @file can_port.c
 *  @brief MCU CAN 通用 Port 层实现
 */
#include "can_port.h"
#include "board_can_config.h"
#include CFG_CAN_HAL_HEADER
#include <string.h>

/* 逻辑 CAN 总线到 HAL CAN Handle 的映射 */
static CAN_HandleTypeDef *const s_can_map[EN_CORE_CAN_NUM] = {
    &CFG_CAN_HAL_HANDLE
};

/* RX 回调和用户上下文 */
static core_can_rx_cb_t s_rx_cb[EN_CORE_CAN_NUM];
static void *s_rx_ctx[EN_CORE_CAN_NUM];

/* 每条逻辑 CAN 总线的诊断信息 */
static core_can_diag_t s_diag[EN_CORE_CAN_NUM];

/* 防止同一时间发送和轮询 */
static uint8_t s_sending[EN_CORE_CAN_NUM];
static uint8_t s_polling[EN_CORE_CAN_NUM];

/* 检查逻辑 CAN 编号是否合法。 */
static int valid_id(en_core_can_t id)
{
    return (uint32_t)id < (uint32_t)EN_CORE_CAN_NUM;
}

/* HAL 状态映射到平台错误码 */
static platform_err_t map_hal(HAL_StatusTypeDef status)
{
    if (status == HAL_OK) return PLATFORM_ERR_OK;
    if (status == HAL_BUSY) return PLATFORM_ERR_BUSY;
    if (status == HAL_TIMEOUT) return PLATFORM_ERR_TIMEOUT;
    return PLATFORM_ERR_FAIL;
}

/* Console may read while the lower-priority arm task writes diagnostics.
 * Protect both sides of each diagnostic publication, not just the reader.
 * HAL waits/callbacks never execute with interrupts masked. */
static uint32_t diag_enter(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return mask;
}
static void diag_exit(uint32_t mask)
{
    __DMB();
    __set_PRIMASK(mask);
}
static void mark_faulted(en_core_can_t id)
{
    uint32_t mask = diag_enter();
    s_diag[id].faulted = 1U;
    diag_exit(mask);
}
static void abort_problem(en_core_can_t id, uint8_t timeout)
{
    uint32_t mask = diag_enter();
    s_diag[id].faulted = 1U;
    if (timeout != 0U) s_diag[id].abort_timeout_count++;
    else s_diag[id].abort_error_count++;
    diag_exit(mask);
}
static void record_tx(en_core_can_t id, platform_err_t err, uint32_t tsr,
                      uint32_t mailbox, uint32_t shift, uint8_t completed,
                      uint8_t bus_off)
{
    uint32_t hal_error = HAL_CAN_GetError(s_can_map[id]);
    uint32_t esr = s_can_map[id]->Instance->ESR;
    uint32_t mask = diag_enter();
    core_can_diag_t *d = &s_diag[id];
    d->last_hal_error = hal_error;
    d->last_esr = esr;
    d->last_tsr = tsr;
    d->last_tx_mailbox = mailbox;
    if (err == PLATFORM_ERR_OK) d->tx_ok_count++;
    else {
        d->tx_error_count++;
        d->last_tx_error_tsr = tsr;
        if (err == PLATFORM_ERR_TIMEOUT) d->tx_timeout_count++;
    }
    /* Examine only the submitted mailbox, only a completed request.
     * Stale status from another mailbox cannot explain this transaction. */
    if (completed != 0U) {
        if ((tsr & (CAN_TSR_ALST0 << shift)) != 0U) d->arbitration_loss_count++;
        if ((tsr & (CAN_TSR_TERR0 << shift)) != 0U) d->bus_error_count++;
    }
    if (bus_off != 0U) d->bus_error_count++;
    diag_exit(mask);
}

/* 保存最后一次 HAL 错误和 ESR */
static void save_error(en_core_can_t id)
{
    uint32_t hal_error = HAL_CAN_GetError(s_can_map[id]);
    uint32_t esr = s_can_map[id]->Instance->ESR;
    uint32_t mask = diag_enter();
    s_diag[id].last_hal_error = hal_error;
    s_diag[id].last_esr = esr;
    diag_exit(mask);
}


/**
 * @brief 获取 Port 使用的毫秒时间基准
 *
 * 当前 STM32F407 实现直接返回 HAL_GetTick()。
 */
uint32_t core_can_get_tick_ms(void) { return HAL_GetTick(); }


/**
 * @brief 注册 CAN RX 回调
 *
 * @param id 逻辑 CAN 总线
 * @param cb 接收回调，不能为空
 * @param ctx 用户上下文，可为空
 *
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_ALREADY_INIT
 */
platform_err_t core_can_reg_rx(en_core_can_t id,
                               core_can_rx_cb_t cb,
                               void *ctx)
{
    if ((!valid_id(id)) || (cb == NULL)) {
        return PLATFORM_ERR_PARAM;
    }

    /* 当前只允许注册一次，防止运行过程中被意外覆盖 */
    if (s_rx_cb[id] != NULL) {
        return PLATFORM_ERR_ALREADY_INIT;
    }

    s_rx_cb[id]  = cb;
    s_rx_ctx[id] = ctx;

    return PLATFORM_ERR_OK;
}

/**
 * @brief 配置接收滤波器并启动 CAN
 *
 * @param id 逻辑 CAN 总线
 *
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_ALREADY_INIT
 */
platform_err_t core_can_start(en_core_can_t id)
{
    CAN_FilterTypeDef filter = {0};
    HAL_StatusTypeDef status;

    if (!valid_id(id)) {
        return PLATFORM_ERR_PARAM;
    }

    if (s_diag[id].started != 0U) {
        return PLATFORM_ERR_ALREADY_INIT;
    }

    /*
     * 32 位掩码模式。
     * ID 和 MASK 都显式写 0，避免依赖“结构体初始化为 0”的隐含语义。
     */
    filter.FilterBank = CFG_CAN_FILTER_BANK;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;

    filter.FilterIdHigh     = 0x0000U;
    filter.FilterIdLow      = 0x0000U;
    filter.FilterMaskIdHigh = 0x0000U;
    filter.FilterMaskIdLow  = 0x0000U;

    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation     = ENABLE;

    status = HAL_CAN_ConfigFilter(s_can_map[id], &filter);

    if (status == HAL_OK) {
        status = HAL_CAN_Start(s_can_map[id]);
    }

    if (status != HAL_OK) {
        save_error(id);
        return map_hal(status);
    }

    uint32_t mask = diag_enter();
    s_diag[id].started = 1U;
    s_diag[id].faulted = 0U;
    diag_exit(mask);

    return PLATFORM_ERR_OK;
}

/**
 * @brief 停止 CAN 总线
 *
 * @param id 逻辑 CAN 总线
 *
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_NOT_INIT
 */
platform_err_t core_can_stop(en_core_can_t id)
{
    HAL_StatusTypeDef status;
    uint32_t start;

    if (!valid_id(id)) {
        return PLATFORM_ERR_PARAM;
    }

    if (s_diag[id].started == 0U) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }

    if ((s_sending[id] != 0U) || (s_polling[id] != 0U)) {
        return PLATFORM_ERR_BUSY;
    }

    /* 终止所有可能仍然 pending 的发送请求 */
    status = HAL_CAN_AbortTxRequest(
        s_can_map[id],
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);

    if (status != HAL_OK) {
        abort_problem(id, 0U);
        save_error(id);
        return map_hal(status);
    }

    /*
     * Abort 是硬件过程，不是假设调用返回后邮箱立即空闲。
     * 因此有界等待所有 pending 请求真正结束。
     */
    start = HAL_GetTick();

    while (HAL_CAN_IsTxMessagePending(
               s_can_map[id],
               CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2) != 0U) {

        if ((uint32_t)(HAL_GetTick() - start) >= CFG_CAN_ABORT_TIMEOUT_MS) {
            abort_problem(id, 1U);
            save_error(id);
            return PLATFORM_ERR_TIMEOUT;
        }
    }

    status = HAL_CAN_Stop(s_can_map[id]);

    if (status != HAL_OK) {
        save_error(id);
        return map_hal(status);
    }

    uint32_t mask = diag_enter();
    s_diag[id].started = 0U;
    diag_exit(mask);

    return PLATFORM_ERR_OK;
}

/** @brief 恢复本地端口故障 普通 Bus-Off 由硬件恢复 */
platform_err_t core_can_recover(en_core_can_t id)
{
    if (!valid_id(id)) {
        return PLATFORM_ERR_PARAM;
    }
    if (s_sending[id] != 0U || s_polling[id] != 0U) {
        return PLATFORM_ERR_BUSY;
    }

    CAN_HandleTypeDef *h = s_can_map[id];
    if (s_diag[id].faulted == 0U) {
        if (s_diag[id].started == 0U) {
            return PLATFORM_ERR_NOT_INITIALIZED;
        }
        /* 普通 Bus-Off 交给 bxCAN 的自动恢复。 */
        if ((h->Instance->ESR & CAN_ESR_BOFF) != 0U) {
            return PLATFORM_ERR_BUSY;
        }
        /* 丢弃恢复前留在 FIFO 的旧回包 由任务重新请求反馈。 */
        const uint32_t queued = HAL_CAN_GetRxFifoFillLevel(h, CAN_RX_FIFO0);
        for (uint32_t i = 0U; i < queued; ++i) {
            CAN_RxHeaderTypeDef header;
            uint8_t data[8];
            if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &header, data) != HAL_OK) {
                save_error(id);
                return PLATFORM_ERR_BUSY;
            }
        }
        return PLATFORM_ERR_OK;
    }

    /* Abort 已失效时直接复位外设 清掉可能残留的运动帧。 */
    uint32_t mask = diag_enter();
    s_diag[id].started = 0U;
    diag_exit(mask);
    CFG_CAN_FORCE_RESET();
    CFG_CAN_RELEASE_RESET();

    const HAL_StatusTypeDef status = HAL_CAN_Init(h);
    if (status != HAL_OK) {
        save_error(id);
        return map_hal(status);
    }
    return core_can_start(id);
}

/** @brief 轮询接收 FIFO0 保留暂时读失败与端口故障的区别 */
platform_err_t core_can_poll(en_core_can_t id)
{
    CAN_RxHeaderTypeDef header;
    core_can_frame_t frame;
    CAN_HandleTypeDef *h;
    uint32_t n;

    if (!valid_id(id)) {
        return PLATFORM_ERR_PARAM;
    }

    if (s_diag[id].started == 0U) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }

    if (s_polling[id] != 0U) {
        return PLATFORM_ERR_BUSY;
    }

    h = s_can_map[id];

    save_error(id);

    /* Bus-Off 时 CAN 已无法正常通信 */
    if (s_diag[id].faulted != 0U || (h->Instance->ESR & CAN_ESR_BOFF) != 0U) {
        return PLATFORM_ERR_FAIL;
    }

    /*
     * FIFO0 溢出表示至少有一帧数据来不及读取而丢失。
     * 记录一次诊断信息并清除硬件标志，继续排空当前 FIFO0 中的有效帧。
     */
    if (__HAL_CAN_GET_FLAG(h, CAN_FLAG_FOV0) != RESET) {
        __HAL_CAN_CLEAR_FLAG(h, CAN_FLAG_FOV0);

        uint32_t mask = diag_enter();
        s_diag[id].rx_overrun_count++;
        diag_exit(mask);
    }

    s_polling[id] = 1U;

    for (n = 0U; n < CFG_CAN_POLL_BUDGET; ++n) {

        /* FIFO 已空，本轮轮询结束 */
        if (HAL_CAN_GetRxFifoFillLevel(h, CAN_RX_FIFO0) == 0U) {
            break;
        }

        memset(&frame, 0, sizeof(frame));

        if (HAL_CAN_GetRxMessage(h,
                                CAN_RX_FIFO0,
                                &header,
                                frame.data) != HAL_OK) {

            save_error(id);
            uint32_t mask = diag_enter();
            s_diag[id].rx_error_count++;
            diag_exit(mask);
            s_polling[id] = 0U;

            return PLATFORM_ERR_BUSY;
        }

        if (header.DLC > 8U) {
            uint32_t mask = diag_enter();
            s_diag[id].rx_error_count++;
            diag_exit(mask);
            continue;
        }

        /*
         * 将 HAL CAN 帧转换为平台无关 core_can_frame_t。
         * 从这里往上不再暴露 CAN_RxHeaderTypeDef。
         */
        frame.extended =
            (header.IDE == CAN_ID_EXT) ? 1U : 0U;

        frame.remote =
            (header.RTR == CAN_RTR_REMOTE) ? 1U : 0U;

        frame.id =
            (frame.extended != 0U) ? header.ExtId : header.StdId;

        frame.dlc = (uint8_t)header.DLC;

        /* 保存最近一帧，方便调试 */
        uint32_t mask = diag_enter();
        s_diag[id].last_rx = frame;
        s_diag[id].rx_count++;
        diag_exit(mask);

        /*
         * 回调在当前主循环调用栈中执行，不在 ISR 中。
         * callback 只能消费数据，不允许重新调用 send/stop/poll。
         */
        if (s_rx_cb[id] != NULL) {
            s_rx_cb[id](&frame, s_rx_ctx[id]);
        }
    }

    s_polling[id] = 0U;

    return PLATFORM_ERR_OK;
}

/**
 * @brief 有界阻塞发送一帧经典 CAN
 *
 * @param id         逻辑 CAN 总线
 * @param frame      待发送 CAN 帧
 * @param timeout_ms 最大等待时间，必须 > 0
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_TIMEOUT/PLATFORM_ERR_NOT_INIT
 */
platform_err_t core_can_send(en_core_can_t id,
                             const core_can_frame_t *frame,
                             uint32_t timeout_ms)
{
    CAN_TxHeaderTypeDef header = {0};
    CAN_HandleTypeDef *h;

    uint32_t mailbox = 0U;
    uint32_t start;
    uint32_t shift = 0U;
    uint32_t tsr = 0U;
    uint32_t abort_start;
    uint8_t completed = 0U;

    platform_err_t err = PLATFORM_ERR_OK;
    HAL_StatusTypeDef status;

    uint8_t data[8] = {0};

    /* 0. 参数检查 */
    if ((!valid_id(id)) ||
        (frame == NULL) ||
        (frame->dlc > 8U) ||
        (frame->extended > 1U) ||
        (frame->remote > 1U) ||
        (timeout_ms == 0U) ||
        (timeout_ms > 0x7FFFFFFFU) ||
        (frame->id >
         ((frame->extended != 0U) ? 0x1FFFFFFFU : 0x7FFU))) {

        return PLATFORM_ERR_PARAM;
    }

    if (s_diag[id].started == 0U) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }

    if (s_diag[id].faulted != 0U) {
        return PLATFORM_ERR_FAIL;
    }

    if ((s_sending[id] != 0U) || (s_polling[id] != 0U)) {
        return PLATFORM_ERR_BUSY;
    }

    /* 1. 检查 CAN 当前状态 */
    h = s_can_map[id];

    if ((h->Instance->ESR & CAN_ESR_BOFF) != 0U) {

        record_tx(id, PLATFORM_ERR_FAIL, h->Instance->TSR, 0U, 0U, 0U, 1U);
        return PLATFORM_ERR_FAIL;
    }

    s_sending[id] = 1U;
    tsr = h->Instance->TSR;

    /*
     * timeout_ms 从开始等待发送资源时就开始计时，
     * 因此“等待邮箱 + 等待 TX 完成”共用同一个总超时。
     */
    start = HAL_GetTick();

    /* 2. 等待至少一个空闲 TX Mailbox */

    while (HAL_CAN_GetTxMailboxesFreeLevel(h) == 0U) {

        /* 等待TX时仍消费RX；回调只解析数据，禁止回调重入发送。 */
        (void)core_can_poll(id);

        if ((uint32_t)(HAL_GetTick() - start) >= timeout_ms) {
            tsr = h->Instance->TSR;
            err = PLATFORM_ERR_TIMEOUT;
            goto finish;
        }
    }

    /* 3. 将平台无关 CAN 帧转换为 HAL CAN Header */

    header.IDE =
        (frame->extended != 0U) ? CAN_ID_EXT : CAN_ID_STD;

    header.RTR =
        (frame->remote != 0U) ? CAN_RTR_REMOTE : CAN_RTR_DATA;

    if (frame->extended != 0U) {
        header.ExtId = frame->id;
        header.StdId = 0U;
    }
    else {
        header.StdId = frame->id;
        header.ExtId = 0U;
    }

    header.DLC = frame->dlc;
    header.TransmitGlobalTime = DISABLE;

    /*
     * HAL 最终会操作完整 CAN 数据寄存器。
     * 即便 DLC < 8，也给它一个完整的 8 字节本地数组。
     */
    memcpy(data, frame->data, frame->dlc);

    /* 4. 提交发送 */

    /*
     * Port 独占 CAN TX，且当前不开 TX 完成中断。
     * 发送新帧前清掉三个邮箱以前残留的完成标志，
     * 防止把旧 TXOK 误认为本次发送成功。
     */
    __HAL_CAN_CLEAR_FLAG(h, CAN_FLAG_RQCP0);
    __HAL_CAN_CLEAR_FLAG(h, CAN_FLAG_RQCP1);
    __HAL_CAN_CLEAR_FLAG(h, CAN_FLAG_RQCP2);

    status = HAL_CAN_AddTxMessage(h,
                                 &header,
                                 data,
                                 &mailbox);

    if (status != HAL_OK) {
        tsr = h->Instance->TSR;
        err = map_hal(status);
        goto finish;
    }

    /*
     * bxCAN TSR 中：
     *
     * Mailbox0 对应 bit 0...
     * Mailbox1 对应 bit 8...
     * Mailbox2 对应 bit 16...
     *
     * 因此根据 HAL 返回的 mailbox 计算位移量。
     */
    if (mailbox != CAN_TX_MAILBOX0 && mailbox != CAN_TX_MAILBOX1 && mailbox != CAN_TX_MAILBOX2) {
        tsr = h->Instance->TSR;
        mark_faulted(id);
        err = PLATFORM_ERR_FAIL;
        goto finish;
    }
    shift =
        (mailbox == CAN_TX_MAILBOX0) ? 0U :
        (mailbox == CAN_TX_MAILBOX1) ? 8U :
                                       16U;

    /* 5. 等待发送请求完成，并检查 TXOK */
    for (;;) {

        (void)core_can_poll(id);

        tsr = h->Instance->TSR;

        /*
         * RQCP = Request Completed。
         *
         * 注意：
         * “邮箱不再 pending”并不能证明成功，
         * 可能是成功、失败或取消。
         * 因此必须进一步检查 TXOK。
         */
        if ((tsr & (CAN_TSR_RQCP0 << shift)) != 0U) {

            completed = 1U;
            if ((tsr & (CAN_TSR_TXOK0 << shift)) != 0U &&
                (tsr & ((CAN_TSR_ALST0 | CAN_TSR_TERR0) << shift)) == 0U) {
                err = PLATFORM_ERR_OK;
            }
            else {
                err = PLATFORM_ERR_FAIL;
            }

            break;
        }

        if ((uint32_t)(HAL_GetTick() - start) >= timeout_ms) {
            err = PLATFORM_ERR_TIMEOUT;
            break;
        }
    }

    /* 6. 发送失败：Abort 当前邮箱 */
    if (err != PLATFORM_ERR_OK) {

        save_error(id);

        status = HAL_CAN_AbortTxRequest(h, mailbox);
        if (status != HAL_OK) abort_problem(id, 0U);
        abort_start = HAL_GetTick();

        /*
         * 等待该邮箱真正不再 pending。
         * 如果连 Abort 都无法在限定时间完成，
         * 则认为 CAN Port 状态已经不可靠。
         */
        while (HAL_CAN_IsTxMessagePending(h, mailbox) != 0U) {

            if ((status != HAL_OK) ||
                ((uint32_t)(HAL_GetTick() - abort_start) >=
                 CFG_CAN_ABORT_TIMEOUT_MS)) {

                if (status == HAL_OK) abort_problem(id, 1U);
                break;
            }
        }
    }


finish:

    /* 7. 更新诊断信息并退出 */
    /* Preserve the decision snapshot before Abort clears completion flags.
     * A late TXOK after the deadline never turns TIMEOUT into success. */
    record_tx(id, err, tsr, mailbox, shift, completed, 0U);
    s_sending[id] = 0U;

    return err;
}


/**
 * @brief 读取 CAN Port 诊断信息快照
 * 
 * @param id 逻辑 CAN 总线
 * @param out 输出诊断信息
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_NOT_INIT
 */
platform_err_t core_can_get_diag(en_core_can_t id,
                                 core_can_diag_t *out)
{
    if ((!valid_id(id)) || (out == NULL)) {
        return PLATFORM_ERR_PARAM;
    }

    uint32_t mask = diag_enter();
    *out = s_diag[id];
    diag_exit(mask);

    return PLATFORM_ERR_OK;
}
