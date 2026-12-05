/* 测试配置 用真实状态机模拟到站成功和动作超时。 */
#define ARM_STATIONS {{.node = FIELD_NODE_RAW, .action = ARM_ACTION_PICK}, \
                      {.node = FIELD_NODE_PROCESS, .action = ARM_ACTION_PLACE}}
#define ARM_PICK_STEPS {{.kind = ARM_STEP_WAIT, .target.wait_ms = 300U}}
#define ARM_PLACE_STEPS {{.kind = ARM_STEP_MOVE, .target.move = {.axes = ARM_AXIS_R, .r_deg = 20.0f}, .timeout_ms = 30U}}
