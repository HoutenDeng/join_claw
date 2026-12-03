#include "can_driver_types.hpp"
#include "eth/eth.hpp"
#include "fdcan.h"
#include "gpio_driver.hpp"
#include "cmsis_os2.h"
#include "main.h"
#include "stm32h723xx.h"
#include "tim.h"
#include "claw.hpp"
#include "can_driver.hpp"
#include "gpmd_esc.hpp"
#include <cstring>
#include "static_object.hpp"
#include "dm.hpp"
#include "motor_vel_controller.hpp"
#include "motor_trajectory.hpp"
#include "watchdog.hpp"

using DMMotor = motors::DMMotor;
using MotorVelController = controllers::MotorVelController;
using MotorTrajectory    = trajectory::MotorTrajectory<1>;

volatile constexpr float motor_ref_deg = 720.0f;
volatile float motor_angle_deg = 0.0f;

static void Check(bool success) //检查函数
{
    if (!success)
    {
    Error_Handler();
    }
}
namespace JoinClaw
{
    namespace
    {
    bsp::gpio::GpioPinInput photogate{
        GPIOB, KEY0_Pin
    };
    bsp::can::Can canBus{ hfdcan1 };
    memory::StaticObject<DMMotor> motor;
    memory::StaticObject<MotorVelController> motor_controller;
    memory::StaticObject<MotorTrajectory> motor_trajectory;
    } // namespace

    /*函数的两个参数用不到，所以不需要写变量名*/
    void setPhotogateCount(const bsp::gpio::GpioPinInput* ,uint32_t )
    {
        notifyClawTrigger();
    }

    void initPhotogate()
    {
        bsp::gpio::RegisterExtiCallback(&photogate,setPhotogateCount);
    }

    

    void AppDeviceInit()
    {
        INIT_OBJECT(motor, {
        .can = canBus,
        .id0 = 0x09,
        .type = DMMotor::Type::S3519,
        .mode = DMMotor::Mode::Vel,
        // 必须与实际电调配置一致。
        .pos_max_rad = 12.5f,
        .vel_max_rad = 200.0f,
        .tor_max = 10.0f,
        .auto_zero = false,
        .reverse = false,
        .reduction_rate = 1.0f,
        .can_fd_brs = true, //用来切换是否开启数据段加速。DM电机在5M波特率下该开关

        });


        INIT_OBJECT(motor_controller,motor,{
        .ctrl_mode = controllers::ControlMode::InternalVel,
        .internal_set_ratio = 1,
        });

        INIT_OBJECT(motor_trajectory, &*motor_controller, {
        .max_spd = 90.0f, // deg/s
        .max_acc = 180.0f, // deg/s²
        .max_jerk = 720.0f, // deg/s³
        }, {
        .Kp = 4.0f,
        .Kd = 0.0f,
        .abs_output_max = 30.0f, // 位置补偿速度上限（deg/s）
        });
        
        //初始化0号CAN_Filter，掩码模式配置接收哪些ID的报文
        Check(DMMotor::CAN_FilterInit(canBus, 0)
        == bsp::can::Status::Ok);

        //配置对未命中的报文的处理方式（通过配置GlobalFilter来丢弃）
        Check(canBus.configure_filter(bsp::can::GlobalFilter{})
        == bsp::can::Status::Ok);
        //TDC，即发送延时补偿。CAN控制器发数据时也需要从RX引脚回读总线电平看是否发送成功，这个

        Check(canBus.configure_tx_delay_compensation({.enabled=true,.offset_mtq=12,
            .filter_mtq=0})
        == bsp::can::Status::Ok);
        //由于驱动库逻辑是在构造电机时就直接注册对应的回调函数，而start函数会把对应的总线回调注
        // 册到HAL中，所以我们必须在构造电机之后再启动总线，否则会出现回调函数未注册的情况。
        Check(canBus.start() == bsp::can::Status::Ok);
    }

    void waitAllConnected()
    {
        while (!motor->isConnected())
        {
        // DM 按“一收一回”使用。
        // 当前尚未使能，ping() 发送失能包以请求反馈。
        motor->ping();
        osDelay(1);
        }
        }

    void app_device_enableControl()
    {
        // 获取控制权，同时由 DM 驱动尝试发送使能包
        Check(motor_controller->enable());
        motor_controller->setRef(motor_ref_deg, 5.0f);
    }

    void update_1kHz()
    {
        motor->ping();
        static unsigned tick = 0;
        ++tick;
        if (tick % 2 == 1)
        motor_trajectory->errorUpdate(); // 奇数拍： 500 Hz
        if (tick == 10)
        {
        motor_trajectory->profileUpdate(0.010f); // 第 10 拍： 100 Hz， 步长 10ms
        tick = 0;
        } motor_trajectory->controllerUpdate(); // 每拍： 1 kHz
        motor_angle_deg = motor->getAngle();
    }

} // namespace JoinClaw

    
extern "C" void TIM_Callback_1kHz(TIM_HandleTypeDef* htim)
{
    if (htim != &htim5)
    return;
    //驱动库的看门狗服务， 每次更新时把snack喂狗， 每次收到电机反馈时补满snack， 如果snack被吃完了说明电机掉线了， 可以用来检测电机在线状态。
    service::Watchdog::EatAll();
    JoinClaw::update_1kHz();
}


extern "C" void Init(void* argument)
{
    /* 初始化代码 */
    JoinClaw::initPhotogate();
    JoinClaw::AppDeviceInit();
    JoinClaw::waitAllConnected();
    JoinClaw::app_device_enableControl();
    static const osThreadAttr_t clawTaskAttr = {
    .name       = "claw",
    .stack_size = 2048,                      // 2 KB，够状态机 + 组帧
    .priority   = (osPriority_t)osPriorityAboveNormal,
    };
    JoinClaw::clawTaskHandle = osThreadNew(ClawTask, nullptr, &clawTaskAttr);
    Check(JoinClaw::clawTaskHandle != nullptr);
    
    /* 初始化完成后退出线程 */
    ETH_Init();
    osThreadExit();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
}
