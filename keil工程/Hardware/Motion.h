#ifndef __MOTION_H
#define __MOTION_H

#include <stdint.h>

/**
  * @file  Motion.h
  * @brief 小车运动控制与指令执行封装（前进/后退/左右转/停止/调速/导航到点）。
  *
  * 串口指令（Serial Bluetooth Terminal 每行一条，\r 或 \n 结尾，不区分大小写）：
  *   F          前进（带 JY61P 航向闭环，自动纠偏保持直线）
  *   B          后退（带航向闭环）
  *   L          原地左转（左轮后退、右轮前进）
  *   R          原地右转（左轮前进、右轮后退）
  *   S          停止（先短时反接制动、再高边短接制动保持，不滑行）
  *   V50        设置速度百分比为 50（范围 0~100，也可写成 V,50 或 V 50）；
 *              手动 F/B/L/R 直接使用该百分比，导航 G 按比例（基准 V50）同步缩放巡航/慢速
  *   G,100,50   导航到坐标 (X=100cm, Y=50cm) 处并停止（也支持 G 100 50）
  *
  * 所有指令由本模块解析后调用 Servo_SetWheelSpeed() 执行，OLED 通过
  * Motion_GetCommandName() 取得中文动作名进行显示。
  */

/* ===== 可直接按实际赛道/电池调参的宏 ===== */
#define MOTION_DEFAULT_SPEED_PERCENT        (50)     /* 上电默认速度百分比 0~100 */
#define MOTION_HEADING_KP                   (1.4f)   /* 航向 P 系数（%差速/度）：过大左右摆，过小车偏得多；先 1.2~1.8 之间试 */
#define MOTION_HEADING_KI                   (0.40f)  /* 航向 I 系数（%差速/(度·s)）：持续纠偏抵消左右轮固有差异，过大会慢摆 */
#define MOTION_HEADING_KD                   (0.12f)  /* 航向阻尼系数（%差速/(度/s)）：用左右轮速差算角速度，抑制摇摆 */
#define MOTION_HEADING_I_ZONE_DEG           (15.0f)  /* 误差小于该角度才积分，防止大偏差时积分累积 */
#define MOTION_HEADING_I_LIMIT              (30.0f)  /* 积分项上限（度·秒）：×KI=最大 12% 持续纠偏，用来抵消单侧偏弱 */
#define MOTION_HEADING_D_FILTER_S           (0.08f)  /* 阻尼项一阶低通时间常数（s），滤掉编码器速度毛刺 */
#define MOTION_TRACK_WIDTH_MM               (150.0f) /* 左右驱动轮中心距，mm：仅用于把 (vR-vL) 换算成角速度，估测即可 */
#define MOTION_STRAIGHT_TRIM_PERCENT        (0.0f)   /* 直行配平（%）：正=左轮多/右轮少（车往右修）。车总往左偏调 +3~+8，总往右偏调 -3~-8 */
#define MOTION_MAX_STEER_CORRECTION         (20)     /* 差速纠偏最大百分比 */
#define MOTION_STEER_CORRECTION_RATIO       (0.75f)  /* 纠偏量不超过基础速度的该比例，防内侧轮反转原地打转 */
#define MOTION_STEER_SLEW_PERCENT_PER_S     (140.0f) /* 纠偏量变化率上限（%/s），使打舵平滑 */
#define MOTION_STEER_SIGN                   (+1.0f)  /* 若发现偏航越纠越偏，改成 -1.0f */

#define MOTION_GOTO_SPEED_PERCENT           (25)     /* 导航巡航基准百分比（对应默认 V50，死区补偿后约 70% 占空比）；
                                                     * 实际巡航 = 当前 V 设定 × 25 / 50（V30→15，V50→25，V70→35，V100→50） */
#define MOTION_GOTO_SLOW_SPEED_PERCENT      (12)     /* 导航接近目标时的慢速基准百分比（对应默认 V50，死区补偿后约 65% 占空比）；
                                                     * 实际慢速 = 当前 V 设定 × 12 / 50（V30→7，V50→12，V70→17，V100→24） */
#define MOTION_GOTO_SLOW_DISTANCE_MM        (250.0f) /* 距目标小于该值开始降速并锁定航向，mm */
#define MOTION_GOTO_HEADING_LOCK_MM         (250.0f) /* 进入该距离后锁定进入时的目标方位角，mm */
#define MOTION_GOTO_STOP_RADIUS_MM          (50.0f)  /* 停止移动判定半径：进入该半径才触发停车/反接制动，mm（必须小于到达判定半径） */
#define MOTION_GOTO_ARRIVE_RADIUS_MM        (90.0f)  /* 判定到达半径：停稳后距目标 ≤ 该值即完成导航，mm（大于停止移动判定半径，形成滞环防边界来回走） */
#define MOTION_GOTO_ALIGN_ENTER_DEG         (25.0f)  /* 航向误差大于该值才原地对准，度（滞环上限） */
#define MOTION_GOTO_ALIGN_DONE_DEG          (8.0f)   /* 原地对准到该误差以内转直线行驶，度（滞环下限） */
#define MOTION_GOTO_ALIGN_TURN_MIN          (6)      /* 原地对准最小差速指令百分比（死区补偿后约 62% 占空比） */
#define MOTION_GOTO_ALIGN_TURN_MAX          (16)     /* 原地对准最大差速指令百分比（死区补偿后约 66% 占空比） */
#define MOTION_GOTO_BRAKE_LEAD_S            (0.06f)  /* 提前制动预留时间：预测停车点 = 当前位置 - 当前轮速×该值，s。反接制动停得快，不能再用滑行的 0.25s */
#define MOTION_GOTO_BRAKE_TRIGGER_MAX_MM    (MOTION_GOTO_ARRIVE_RADIUS_MM - 10.0f) /* 动态提前制动触发距离上限（必须仍小于到达判定半径），mm */
#define MOTION_GOTO_STOP_SPEED_MM_S         (40.0f)  /* 制动判定停稳的轮速阈值，mm/s（越小停得越干脆） */
#define MOTION_GOTO_SETTLE_TICKS            (3)      /* 连续多少个 10ms 控制周期都低于停稳阈值才判停稳、判到达（防反接过零瞬间误判） */
#define MOTION_GOTO_MAX_RETRY               (3)      /* 停车后仍未进到达圈时最多重新靠近几次；超过则直接停住，防止终点附近反复来回 */

/** 运动模式编号（同时作为遥测帧里的 mode 字段） */
typedef enum
{
    MOTION_MODE_STOP        = 0,
    MOTION_MODE_FORWARD     = 1,
    MOTION_MODE_BACKWARD    = 2,
    MOTION_MODE_TURN_LEFT   = 3,
    MOTION_MODE_TURN_RIGHT  = 4,
    MOTION_MODE_GOTO        = 5
} Motion_Mode_t;

/**
  * @brief  初始化运动控制模块（停止状态、默认速度、清空 PID 状态）。
  * @param  无
  * @return 无
  */
void Motion_Init(void);

/**
  * @brief  解析并执行一条串口指令（由 main 在 Serial_ReadLine 后调用）。
  * @param  CommandLine 以 '\0' 结尾的指令字符串，不含 \r/\n；
  *                     支持 F/B/L/R/S/V<nn>/G,<x_cm>,<y_cm>，不区分大小写。
  * @return 无
  * @note   非法或无法识别的指令会被忽略，不改变当前运动状态。
  */
void Motion_ExecuteCommand(const char *CommandLine);

/**
  * @brief  运动控制周期任务，建议每 10ms 调用一次。
  * @param  DeltaTimeMs 距上次调用的毫秒数，用于航向 PID 积分和导航减速。
  * @return 无
  * @note   根据当前模式计算左右轮目标转速并调用 Servo_SetWheelSpeed()。
  */
void Motion_ControlStep(uint16_t DeltaTimeMs);

/**
  * @brief  获取当前运动模式。
  * @param  无
  * @return 枚举 Motion_Mode_t 对应的模式编号（0=停止，1=前进，2=后退，3=左转，4=右转，5=导航）。
  */
uint8_t Motion_GetMode(void);

/**
  * @brief  获取当前模式的中文名称（UTF-8），用于 OLED 显示。
  * @param  无
  * @return 指向静态字符串的指针："停止"/"前进"/"后退"/"左转"/"右转"/"导航"。
  */
const char *Motion_GetCommandName(void);

/**
  * @brief  获取当前设定的速度百分比。
  * @param  无
  * @return 速度百分比，范围 0~100。
  */
int16_t Motion_GetSpeedPercent(void);

#endif
