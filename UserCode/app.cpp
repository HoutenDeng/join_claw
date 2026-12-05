#include "can_driver_types.hpp"
#include "eth/eth.hpp"
#include "fdcan.h"
#include "gpio_driver.hpp"
#include "cmsis_os2.h"
#include "main.h"
#include "stm32h723xx.h"
#include "tim.h"
#include "can_driver.hpp"
#include <cstdint>
#include <cstring>
#include "static_object.hpp"
#include "gpmd.hpp"
#include "motor_vel_controller.hpp"
#include "motor_trajectory.hpp"
#include "watchdog.hpp"
#include <cmath>


using GPMDMotor = motors::GPMD;
using MotorVelController = controllers::MotorVelController;
using MotorTrajectory    = trajectory::MotorTrajectory<1>;

volatile float motor_ref_deg = 100.0f;
volatile float motor_angle_deg = 0.0f;
volatile float start_deg = 0.0f;
constexpr uint16_t GPMDId = 187;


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
    memory::StaticObject<GPMDMotor> motor;
    memory::StaticObject<MotorVelController> motor_controller;
    memory::StaticObject<MotorTrajectory> motor_trajectory;
    } // namespace


    /*函数的两个参数用不到，所以不需要写变量名*/
    void setPhotogateCount(const bsp::gpio::GpioPinInput* ,uint32_t )
    {
        motor_ref_deg = 360.0f;
    }

    void initPhotogate()
    {
        bsp::gpio::RegisterExtiCallback(&photogate,setPhotogateCount);
    }

    

    void AppDeviceInit()
    {
        INIT_OBJECT(motor, {
        .can = canBus,
        .id = GPMDId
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
        Check(GPMDMotor::CAN_FilterInit(canBus, 0,GPMDId)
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

    float last_ref_deg = 0.0f;

    void WaitAllConnected()
    {
        while (!motor->isConnected())
        {
            motor->setReady();
            osDelay(1);
        }
    }

    void app_device_enableControl()
    {
        start_deg = motor->getAngle();
        motor_ref_deg = start_deg + 100.0f;
        Check(motor_trajectory->enable());
        last_ref_deg = motor_ref_deg;
        Check(motor_trajectory->setTarget(last_ref_deg));
    }

    static void updateTarget()
    {
        const float ref = motor_ref_deg;
        if (!std::isfinite(ref) || ref == last_ref_deg)
            return;
        
        last_ref_deg = ref;
        // 沿当前参考轨迹衔接； 求解失败时， setTarget 保留原轨迹。
        motor_trajectory->setTarget(ref, trajectory::LinkMode::PreviousCurve);
    }


    void update_1kHz()
    {
        motor_angle_deg = motor->getAngle();
        if (motor_angle_deg - start_deg > 100.0f)
        {
            motor_ref_deg = start_deg;
        }
        if (motor_angle_deg - start_deg < 0.0f)
        {
            motor_ref_deg = start_deg + 100.0f;
        }
        motor->setInternalPosition(motor_ref_deg, 0.0f);
    }

    
    void update_1kHz_1()
    {
        static unsigned tick = 0;
        ++tick;
        if (tick % 2 == 1)
            motor_trajectory->errorUpdate(); // 奇数拍： 500 Hz
        if (tick == 10)
        {
            motor_trajectory->profileUpdate(0.010f); // 第 10 拍： 100 Hz， 步长 10ms
            tick = 0;
        }
        motor_trajectory->controllerUpdate(); // 每拍： 1 kHz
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
    JoinClaw::WaitAllConnected();
    Check(HAL_TIM_RegisterCallback(&htim5,HAL_TIM_PERIOD_ELAPSED_CB_ID,TIM_Callback_1kHz) == HAL_OK);
    JoinClaw::app_device_enableControl();
    Check(HAL_TIM_Base_Start_IT(&htim5) == HAL_OK);
    /* 初始化完成后退出线程 */
    ETH_Init();
    osThreadExit();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    bsp::gpio::DispatchExtiInterrupt(GPIO_Pin);
}
