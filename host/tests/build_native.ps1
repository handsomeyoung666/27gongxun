param([Parameter(Mandatory=$true)][string]$FirmwareRoot,[string]$Gcc='gcc',[string]$BuildDirectory)
$ErrorActionPreference='Stop'
$fw=(Resolve-Path -LiteralPath $FirmwareRoot).Path
$native=Join-Path $PSScriptRoot 'native'
$build=if($BuildDirectory){[IO.Path]::GetFullPath($BuildDirectory)}else{Join-Path $PSScriptRoot 'native-build'}
New-Item -ItemType Directory -Path $build -Force | Out-Null
$nav=Join-Path $fw '02_Service\navigation'
$argsCommon=@('-std=c11','-Wall','-Wextra','-Werror','-O2','-static','-ffunction-sections','-fdata-sections',
 '-I',$native,'-I',$nav,'-I',(Join-Path $fw '02_Service/arm'),'-I',(Join-Path $fw '03_BSP/bsp_zdt/inc'),'-I',(Join-Path $fw '04_Platform/can/inc'),'-I',(Join-Path $fw '02_Service\chassis'),'-I',(Join-Path $fw '04_Platform\common'),
 '-I',(Join-Path $fw '05_Config'),'-I',(Join-Path $fw '01_APP'),
 (Join-Path $fw '02_Service/arm/aux_motor_service.c'),(Join-Path $nav 'field_map.c'),(Join-Path $nav 'planner.c'),(Join-Path $nav 'navigation_service.c'),(Join-Path $native 'stubs.c'))
$armArgs=@('-I',(Join-Path $fw '03_BSP/bsp_m8010/inc'),'-I',(Join-Path $fw '03_BSP/bsp_sts3032/inc'),
 (Join-Path $fw '02_Service/arm/arm_service.c'),(Join-Path $fw '03_BSP/bsp_m8010/src/bsp_m8010.c'),
 (Join-Path $fw '01_APP/m8010_diag.c'),(Join-Path $native 'm8010_hal.c'),(Join-Path $native 'sts3032_stub.c'))
& $Gcc @argsCommon @armArgs (Join-Path $native 'service_test.c') '-Wl,--wrap=nav_plan_next_turn' -lm -o (Join-Path $build 'service_test.exe')
if($LASTEXITCODE -ne 0){throw 'Service test build failed'}
& (Join-Path $build 'service_test.exe')
if($LASTEXITCODE -ne 0){throw 'Service tests failed'}
& $Gcc @argsCommon @armArgs (Join-Path $native 'protocol_runner.c') '-Wl,--gc-sections' -lm -o (Join-Path $build 'protocol_runner.exe')
if($LASTEXITCODE -ne 0){throw 'Protocol runner build failed'}
& $Gcc @argsCommon @armArgs (Join-Path $native 'arm_test.c') '-Wl,--gc-sections' -lm -o (Join-Path $build 'arm_test.exe')
if($LASTEXITCODE -ne 0){throw 'Arm test build failed'}
& (Join-Path $build 'arm_test.exe')
if($LASTEXITCODE -ne 0){throw 'Arm tests failed'}
& $Gcc @argsCommon @armArgs '-include' (Join-Path $native 'arm_station_fixture.h') (Join-Path $native 'arm_station_test.c') -lm -o (Join-Path $build 'arm_station_test.exe')
if($LASTEXITCODE -ne 0){throw 'Arm station test build failed'}
& (Join-Path $build 'arm_station_test.exe')
if($LASTEXITCODE -ne 0){throw 'Arm station test failed'}
& $Gcc @argsCommon @armArgs (Join-Path $native 'aux_test.c') -lm -o (Join-Path $build 'aux_test.exe')
if($LASTEXITCODE -ne 0){throw 'Auxiliary test build failed'}
& (Join-Path $build 'aux_test.exe')
if($LASTEXITCODE -ne 0){throw 'Auxiliary test failed'}
Write-Output "Native checks ready: $build"
$faultArgs=@('-std=c11','-Wall','-Wextra','-Werror','-O2','-static','-I',$native,
 '-I',(Join-Path $fw '02_Service/chassis'),'-I',(Join-Path $fw '03_BSP/bsp_imu/inc'),
 '-I',(Join-Path $fw '03_BSP/bsp_zdt/inc'),'-I',(Join-Path $fw '04_Platform/can/inc'),
 '-I',(Join-Path $fw '04_Platform/common'),'-I',(Join-Path $fw '05_Config'))
& $Gcc @faultArgs (Join-Path $native 'chassis_fault_test.c') (Join-Path $fw '02_Service/chassis/mecanum.c') -lm -o (Join-Path $build 'chassis_fault_test.exe')
if($LASTEXITCODE -ne 0){throw 'Chassis fault test build failed'}
foreach($scenario in @('planned-heading','line-stop','large-count','tx','query','rx-retry','can-recovery','timeout','poll','motor','arm-motor','stop','log-forward','log-reverse','log-forward3','log-reverse4','log-forward5','log-reverse6','large-count-short-window','large-count-per-wheel','wrap-zero','no-group-timeout','idle-rx','stop-short-window')){
 & (Join-Path $build 'chassis_fault_test.exe') $scenario
 if($LASTEXITCODE -ne 0){throw "Fault scenario failed: $scenario"}
}
& $Gcc '-std=c11' '-Wall' '-Wextra' '-Werror' '-O2' '-static' '-I' $native '-I' (Join-Path $fw '04_Platform/can/src') '-I' (Join-Path $fw '04_Platform/can/inc') '-I' (Join-Path $fw '04_Platform/common') '-I' (Join-Path $fw '05_Config') (Join-Path $native 'can_rx_test.c') -o (Join-Path $build 'can_rx_test.exe')
if($LASTEXITCODE -ne 0){throw 'CAN RX test build failed'}
& (Join-Path $build 'can_rx_test.exe')
if($LASTEXITCODE -ne 0){throw 'CAN RX tests failed'}
$imu=Join-Path $fw '03_BSP/bsp_imu'
& $Gcc '-std=c11' '-Wall' '-Wextra' '-Werror' '-O2' '-static' '-I' (Join-Path $imu 'inc') '-I' (Join-Path $fw '04_Platform/usart/inc') '-I' (Join-Path $fw '04_Platform/common') '-I' (Join-Path $fw '05_Config') (Join-Path $imu 'src/wt_imu.c') (Join-Path $imu 'src/wt_imu_adaption.c') (Join-Path $native 'imu_cal_test.c') -o (Join-Path $build 'imu_cal_test.exe')
if($LASTEXITCODE -ne 0){throw 'IMU calibration test build failed'}
& (Join-Path $build 'imu_cal_test.exe')
if($LASTEXITCODE -ne 0){throw 'IMU calibration tests failed'}
