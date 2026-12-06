/**
 * @file bsp.h
 * @brief BSP 层公共硬件契约
 * @author zzm
 */

#ifndef BSP_BSP_H
#define BSP_BSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    BSP_FAULT_NONE = 0U,
    BSP_FAULT_BOARD_PROFILE_UNSET = (1UL << 0),
    BSP_FAULT_EMERGENCY_STOP = (1UL << 1),
    BSP_FAULT_INVALID_ACTUATOR_FRAME = (1UL << 2),
    BSP_FAULT_CONTROL_DEADLINE_MISS = (1UL << 3),
    BSP_FAULT_STALE_ACTUATOR_FRAME = (1UL << 4),
    BSP_FAULT_EXPIRED_ACTUATOR_FRAME = (1UL << 5),
    BSP_FAULT_MOTOR_SAFE_STATE_MISMATCH = (1UL << 6),
    BSP_FAULT_TIMEBASE_INVALID = (1UL << 7)
};

enum {
    BSP_VALIDATION_NONE = 0U,
    BSP_VALIDATION_MOTOR_SAFE_LEVELS = (1UL << 0),
    BSP_VALIDATION_ENCODER_MAPPING = (1UL << 1),
    BSP_VALIDATION_KEY_INPUTS = (1UL << 2),
    BSP_VALIDATION_LINE_INPUTS = (1UL << 3),
    BSP_VALIDATION_IMU_LINK = (1UL << 4),
    BSP_VALIDATION_OPTIONAL_LINK = (1UL << 5),
    BSP_VALIDATION_OLED_BUS = (1UL << 6),
    BSP_VALIDATION_ALL =
        BSP_VALIDATION_MOTOR_SAFE_LEVELS |
        BSP_VALIDATION_ENCODER_MAPPING |
        BSP_VALIDATION_KEY_INPUTS |
        BSP_VALIDATION_LINE_INPUTS |
        BSP_VALIDATION_IMU_LINK |
        BSP_VALIDATION_OPTIONAL_LINK |
        BSP_VALIDATION_OLED_BUS
};

typedef enum {
    BSP_STATUS_OK = 0,
    BSP_STATUS_NOT_CONFIGURED,
    BSP_STATUS_INVALID_ARGUMENT,
    BSP_STATUS_FAULT_LATCHED,
    BSP_STATUS_BUSY
} BSP_Status;

typedef enum {
    BSP_MOTOR_PHYSICAL_DISABLED = 0,
    BSP_MOTOR_PHYSICAL_BLANKING,
    BSP_MOTOR_PHYSICAL_ENABLED,
    BSP_MOTOR_PHYSICAL_FAULT_LATCHED
} BSP_MotorPhysicalState;

typedef enum {
    BSP_COMMIT_ACCEPTED_SAFE = 0,
    BSP_COMMIT_REJECTED_LOCKED,
    BSP_COMMIT_REJECTED_INVALID
} BSP_CommitStatus;

typedef struct {
    BSP_Status status;
    BSP_MotorPhysicalState motor_state;
    bool motor_output_safe;
    // 仅表示 DOUT/DOE 命令状态安全，物理电平仍由 validation 位约束。
    uint32_t fault_bits;
    uint32_t validation_required_bits;
} BSP_InitResult;

typedef struct {
    uint16_t rx_queued;
    uint16_t tx_queued;
    uint32_t rx_overflow_count;
    uint32_t tx_rejected_count;
    uint32_t line_error_count;
    uint32_t overrun_error_count;
    uint32_t break_error_count;
    uint32_t parity_error_count;
    uint32_t framing_error_count;
    uint32_t noise_error_count;
    uint32_t last_rx_us;
    uint32_t max_interbyte_gap_us;
} BSP_UartDiagnostics;

enum {
    BSP_KEY_COUNT = 4,
    BSP_KEY_K1 = (1U << 0),
    BSP_KEY_K2 = (1U << 1),
    BSP_KEY_K3 = (1U << 2),
    BSP_KEY_K4 = (1U << 3),
    BSP_KEY_ALL = BSP_KEY_K1 | BSP_KEY_K2 | BSP_KEY_K3 | BSP_KEY_K4
};

enum {
    BSP_LINE_COUNT = 8,
    BSP_LINE_ALL = 0xFFU
};

typedef struct {
    uint32_t sample_us;
    uint32_t sample_sequence;
    uint32_t raw_transition_count[BSP_KEY_COUNT];
    uint32_t pressed_event_count[BSP_KEY_COUNT];
    uint32_t released_event_count[BSP_KEY_COUNT];
    uint32_t long_press_event_count[BSP_KEY_COUNT];
    uint8_t pin_high_bits;
    uint8_t stable_pressed_bits;
    uint8_t pressed_event_bits;
    uint8_t released_event_bits;
    uint8_t long_pressed_bits;
    uint8_t long_press_event_bits;
} BSP_KeySnapshot;

typedef struct {
    uint32_t sample_us;
    uint32_t sample_sequence;
    uint32_t raw_transition_count[BSP_LINE_COUNT];
    uint8_t pin_high_bits;
    uint8_t active_bits;
    uint8_t active_high_bits;
    bool active_mapping_valid;
} BSP_LineSnapshot;

enum {
    BSP_DISPLAY_ROWS = 8,
    BSP_DISPLAY_COLUMNS = 21
};

typedef enum {
    BSP_DISPLAY_PRIORITY_NORMAL = 0,
    BSP_DISPLAY_PRIORITY_FAULT
} BSP_DisplayPriority;

typedef struct {
    uint8_t characters[BSP_DISPLAY_ROWS][BSP_DISPLAY_COLUMNS];
    uint32_t inverted_columns[BSP_DISPLAY_ROWS];
    BSP_DisplayPriority priority;
} BSP_DisplayFrame;

typedef struct {
    uint32_t submitted_frame_count;
    uint32_t rejected_frame_count;
    uint32_t command_transaction_count;
    uint32_t data_transaction_count;
    uint32_t transmitted_data_bytes;
    uint32_t nack_count;
    uint32_t clock_timeout_count;
    uint32_t recovery_count;
    uint8_t dirty_page_mask;
    uint8_t transfer_page;
    uint8_t transfer_column;
    uint8_t consecutive_error_count;
    bool ready;
    bool suspended;
    bool fault_frame_pending;
} BSP_DisplayDiagnostics;

typedef struct {
    float x;
    float y;
    float z;
    uint16_t auxiliary_raw;
    // 原样保留帧字节 8..9；不同 WIT 帧/型号语义不同，禁止统一当温度。
    uint32_t sequence;
    uint32_t timestamp_us;
    bool valid;
} BSP_ImuVectorSample;

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
    uint16_t auxiliary_raw;
    uint32_t sequence;
    uint32_t timestamp_us;
    bool valid;
} BSP_ImuRawVectorSample;

enum {
    BSP_IMU_OBSERVED_ACCELERATION = (1UL << 0),
    BSP_IMU_OBSERVED_ANGULAR_RATE = (1UL << 1),
    BSP_IMU_OBSERVED_ATTITUDE = (1UL << 2),
    BSP_IMU_OBSERVED_MAGNETIC_FIELD = (1UL << 3),
    BSP_IMU_OBSERVED_ALL_INERTIAL =
        BSP_IMU_OBSERVED_ACCELERATION |
        BSP_IMU_OBSERVED_ANGULAR_RATE |
        BSP_IMU_OBSERVED_ATTITUDE,
    BSP_IMU_OBSERVED_ALL_JY901S =
        BSP_IMU_OBSERVED_ALL_INERTIAL |
        BSP_IMU_OBSERVED_MAGNETIC_FIELD
};

typedef struct {
    BSP_ImuVectorSample acceleration_mps2;
    BSP_ImuVectorSample angular_rate_rad_s;
    BSP_ImuVectorSample attitude_rad;
    BSP_ImuRawVectorSample magnetic_raw;
    uint32_t observed_frame_bits;
    // 按实际收到的帧声明能力；JY901S 应具备四类，HWT101CT 可仅具备角速度与姿态。
    uint32_t checksum_error_count;
    uint32_t unknown_frame_count;
    uint32_t discarded_byte_count;
} BSP_ImuSnapshot;

typedef struct {
    uint32_t now_us;
    uint32_t control_dt_us;
    uint32_t control_deadline_us;
    uint32_t control_cycle_sequence;
    uint32_t control_deadline_miss_count;
    uint32_t encoder_left_a_total;
    uint32_t encoder_left_b_total;
    uint32_t encoder_right_a_total;
    uint32_t encoder_right_b_total;
    uint32_t encoder_left_a_delta;
    uint32_t encoder_left_b_delta;
    uint32_t encoder_right_a_delta;
    uint32_t encoder_right_b_delta;
    int32_t encoder_left_signed_delta;
    int32_t encoder_right_signed_delta;
    uint32_t encoder_unexpected_irq_count;
    uint32_t encoder_unexpected_group_no_intr_count;
    uint32_t encoder_unexpected_group_other_count;
    uint32_t encoder_unexpected_gpio_iidx_count;
    uint32_t encoder_last_unexpected_group_iidx;
    uint32_t encoder_last_unexpected_gpio_iidx;
    uint32_t encoder_sample_us;
    uint32_t encoder_sample_sequence;
    uint32_t digital_sample_us;
    uint32_t last_motor_commit_sequence;
    BSP_KeySnapshot keys;
    BSP_LineSnapshot line;
    bool encoder_signed_mapping_valid;
    BSP_MotorPhysicalState motor_state;
    bool motor_output_commanded_safe;
    BSP_ImuSnapshot imu;
    BSP_UartDiagnostics link_uart;
    BSP_UartDiagnostics imu_uart;
    BSP_DisplayDiagnostics display;
    uint32_t fault_bits;
    uint32_t validation_required_bits;
} BSP_Snapshot;

typedef struct {
    float left_effort;
    float right_effort;
    bool enable;
    uint32_t cycle_sequence;
    uint32_t action_generation;
    uint32_t valid_until_us;
} BSP_ActuatorFrame;

typedef struct {
    BSP_CommitStatus status;
    BSP_MotorPhysicalState physical_state;
    float applied_left_effort;
    float applied_right_effort;
    uint32_t cycle_sequence;
    uint32_t applied_at_us;
    uint32_t fault_bits;
    bool output_commanded_safe;
} BSP_CommitResult;

/**
 * @brief 使用半范围无符号规则判断期限是否位于当前时间之后
 * @param now_us 当前时间
 * @param deadline_us 截止时间
 * @return 期限在未来且距离不超过 INT32_MAX 微秒时为 true
 */
static inline bool BSP_TimeIsFuture(uint32_t now_us, uint32_t deadline_us)
{
    const uint32_t delta_us = deadline_us - now_us;
    return (delta_us != 0U) && (delta_us <= (uint32_t)INT32_MAX);
}

/**
 * @brief 使用半范围无符号规则判断周期序号是否严格更新
 * @param candidate 候选序号
 * @param reference 已接受序号
 * @return 候选严格更新且距离不超过 INT32_MAX 时为 true
 */
static inline bool BSP_SequenceIsNewer(uint32_t candidate, uint32_t reference)
{
    const uint32_t delta = candidate - reference;
    return (delta != 0U) && (delta <= (uint32_t)INT32_MAX);
}

/**
 * @brief 初始化 BSP，失败时必须保持电机物理禁用
 * @return 初始化和安全状态
 */
BSP_InitResult BSP_Init(void);

/**
 * @brief 读取 32 位回绕的单调微秒时间
 * @return 由 1 MHz 控制定时器合成的单调时间戳
 */
uint32_t BSP_TimeNow(void);

/**
 * @brief 尝试取得一个尚未消费的控制快照
 * @param snapshot 输出快照
 * @return 取得新控制周期时为 true
 */
bool BSP_ReadSnapshot(BSP_Snapshot *snapshot);

/**
 * @brief FOUNDATION 兼容名称，转发到 BSP_ReadSnapshot
 * @param snapshot 输出快照
 * @return 取得新控制周期时为 true
 */
static inline bool BSP_ReadControlSnapshot(BSP_Snapshot *snapshot)
{
    return BSP_ReadSnapshot(snapshot);
}

/**
 * @brief 提交一次双轮四通道事务
 * @param frame 归一化执行器帧
 * @return 实际提交结果
 */
BSP_CommitResult BSP_MotorCommit(const BSP_ActuatorFrame *frame);

/**
 * @brief 锁存硬件急停
 */
void BSP_MotorEmergencyStop(void);

/**
 * @brief 在电机保持禁用时尝试恢复硬件锁存
 * @return 恢复检查结果
 */
BSP_Status BSP_MotorTryRecover(void);

/**
 * @brief 从可选链路 RX 环形缓冲读取字节
 * @param data 输出缓冲
 * @param capacity 最大读取字节数
 * @return 实际读取字节数
 */
size_t BSP_LinkRead(uint8_t *data, size_t capacity);

/**
 * @brief 向可选链路 TX 环形缓冲排队字节
 * @param data 输入缓冲
 * @param length 请求写入字节数
 * @return 实际排队字节数
 */
size_t BSP_LinkWrite(const uint8_t *data, size_t length);

/**
 * @brief 提交已经排版的 8×21 ASCII 显示帧
 * @param frame 字符、逐单元反显和优先级
 * @return 接受、参数错误或故障帧占用状态
 */
BSP_Status BSP_DisplaySubmit(const BSP_DisplayFrame *frame);

/**
 * @brief 显式恢复因连续总线错误而暂停的 OLED 服务
 * @return 恢复请求状态
 */
BSP_Status BSP_DisplayTryRecover(void);

/**
 * @brief 推进单次工作量有界的低优先级外设服务
 */
void BSP_BackgroundService(void);

#ifdef __cplusplus
}
#endif

#endif
