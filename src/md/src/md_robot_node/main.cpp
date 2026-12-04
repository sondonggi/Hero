///////////////////////
// main.cpp
// Publisher, Subscrive action added
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "md/msg/md_robot_msg1.hpp"
#include "md/msg/md_robot_msg2.hpp"
#include "rclcpp/rclcpp.hpp"
#include <queue>
#include <chrono>
#include "md_robot_node/global.hpp"
#include "md_robot_node/com.hpp"

#define MAX_CONNECTION_CHECK_COUNT 10

rclcpp::Publisher<md::msg::MdRobotMsg1>::SharedPtr md_robot_message1_pub;
md::msg::MdRobotMsg1 md_robot_msg_pid_pnt_main_data;

rclcpp::Publisher<md::msg::MdRobotMsg2>::SharedPtr md_robot_message2_pub;
md::msg::MdRobotMsg2 md_robot_msg_pid_robot_monitor;

RobotParamDataType robotParamData;

SETTINNG_PARAM_STEP_t byCntInitStep;
uint16_t byCntComStep;
uint32_t velCmdUpdateCount;
uint32_t velCmdRcvCount;
uint32_t pid_response_receive_count;
uint32_t pid_request_cmd_vel_count;
volatile bool mdui_mdt_connection_state;
volatile bool remote_pc_connection_state;

INIT_SETTING_STATE_t fgInitsetting;
uint16_t check_connection_retry_count;

double goal_cmd_speed;     // m/sec
double goal_cmd_ang_speed; // radian/sec
bool reset_pos_flag;
bool reset_alarm_flag;

// --- cmd_vel 워치독(상위 노드/안전 게이트 다운 시 모터 강제 정지) ---
// 마지막으로 cmd_vel(=리매핑된 cmd_vel_safe)을 받은 시각. 일정 시간 명령이
// 끊기면 0 RPM 프레임을 주기적으로 전송해, 컨트롤러가 마지막 RPM을 무한
// 유지하는 것을 막는다. MD 컨트롤러/하드웨어 자체 페일세이프가 없으므로,
// 이 노드가 살아있는 한 이것이 최후의 소프트웨어 안전정지 방어선이다.
static std::chrono::steady_clock::time_point g_last_cmd_vel_time;
static double g_cmd_vel_timeout_sec = 0.3;
static bool g_cmd_vel_ever_received = false;

extern PID_ROBOT_MONITOR_t curr_pid_robot_monitor;
extern PID_PNT_MAIN_DATA_t curr_pid_pnt_main_data;
extern RobotParamDataType robotParamData;
extern SETTINNG_PARAM_STEP_t byCntInitStep;
extern uint16_t byCntComStep;
extern uint32_t velCmdUpdateCount;
extern uint32_t velCmdRcvCount;
extern uint32_t pid_response_receive_count;
extern uint32_t pid_request_cmd_vel_count;
extern volatile bool mdui_mdt_connection_state;
extern volatile bool remote_pc_connection_state;
extern INIT_SETTING_STATE_t fgInitsetting;
extern uint16_t check_connection_retry_count;
extern double goal_cmd_speed;
extern double goal_cmd_ang_speed;
extern bool reset_pos_flag;
extern PID_ROBOT_MONITOR_t curr_pid_robot_monitor; // com.hpp에 정의되어 있다면 extern만
extern PID_PNT_MAIN_DATA_t curr_pid_pnt_main_data; 

extern int InitSerialComm(void);
extern int16_t *RobotSpeedToRPMSpeed(double linear, double angular);

int ReceiveSerialData(std::shared_ptr<rclcpp::Node> node);
void PutMdData(uint8_t byPID, uint8_t byTargetID, const uint8_t *pbyData, uint8_t byDataSize);

void VelCmdRcvTimeoutCallback();
void InitMotorParameter(std::shared_ptr<rclcpp::Node> node); // 노드 포인터 인자 추가
void PidResponseCheck(std::shared_ptr<rclcpp::Node> node); // 노드 포인터 인자 추가
void RequestRobotStatus(std::shared_ptr<rclcpp::Node> node); // 노드 포인터 인자 추가
void PubRobotRPMMessage(void);


// callback function: 1sec period
void VelCmdRcvTimeoutCallback()
{
    static uint32_t old_velCmdRcvCount;
    static uint32_t old_pid_response_receive_count;

    if (velCmdRcvCount == old_velCmdRcvCount)
    {
        goal_cmd_speed = 0;
        goal_cmd_ang_speed = 0;

        if (remote_pc_connection_state == true)
        {
            velCmdUpdateCount++;
            remote_pc_connection_state = false;
        }
    }
    else
    {
        old_velCmdRcvCount = velCmdRcvCount;

        if (remote_pc_connection_state == false)
        {
            remote_pc_connection_state = true;
        }
    }

    if (pid_request_cmd_vel_count > 5)
    {
        if (mdui_mdt_connection_state == true)
        {
            mdui_mdt_connection_state = false;
        }
    }
    else if (pid_request_cmd_vel_count == 2)
    {
        if (mdui_mdt_connection_state == false)
        {
            mdui_mdt_connection_state = true;
        }
    }
}

void InitMotorParameter(void) // If using MDUI
{
    switch (byCntInitStep)
    {
    case SETTING_PARAM_STEP_PID_PNT_VEL_CMD:
    {
        PID_PNT_VEL_CMD_t cmd_data, *p;

#if 1
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_PNT_VEL_CMD(PID NO: %d)", PID_PNT_VEL_CMD);
        // ROS_INFO("size of PID_PNT_VEL_CMD_t: %ld", sizeof(PID_PNT_VEL_CMD_t));
#endif

        p = &cmd_data;
        p->enable_id1 = 1;
        p->rpm_id1 = 0;
        p->enable_id2 = 1;
        p->rpm_id2 = 0;

        if (robotParamData.use_MDUI == 1)
        { // Use only if you use MDUI
            p->req_monitor_id = REQUEST_PID_ROBOT_MONITOR;
        }
        else
        {
            p->req_monitor_id = REQUEST_PNT_MAIN_DATA;
        }

        pid_response_receive_count = 0;
        pid_request_cmd_vel_count = 1;
        PutMdData(PID_PNT_VEL_CMD, robotParamData.nRMID, (const uint8_t *)&cmd_data, sizeof(cmd_data));

        byCntInitStep = SETTING_PARAM_WAIT;
        break;
    }

    case SETTING_PARAM_WAIT:
    {
        if (pid_response_receive_count > 0)
        {
            pid_response_receive_count = 0;
            byCntInitStep = SETTING_PARAM_STEP_PID_ROBOT_PARAM;
        }
        else
        {
            check_connection_retry_count++;
            if (check_connection_retry_count >= MAX_CONNECTION_CHECK_COUNT)
            {
                RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "!!! Error RS232(MDUI) or RS485(MDT) !!!");
                fgInitsetting = INIT_SETTING_STATE_ERROR;
                byCntInitStep = SETTING_PARAM_STEP_DONE;
            }
            else
            {
                byCntInitStep = SETTING_PARAM_STEP_PID_PNT_VEL_CMD;
            }
        }
        break;
    }

    case SETTING_PARAM_STEP_PID_ROBOT_PARAM:
    {
        if (robotParamData.use_MDUI == 1)
        { // Use only if you use MDUI
            PID_ROBOT_PARAM_t cmd_data, *p;

#if 1
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] SETTING_PARAM_STEP_PID_ROBOT_PARAM(PID NO: %d)", SETTING_PARAM_STEP_PID_ROBOT_PARAM);
            // ROS_INFO("size of PID_ROBOT_PARAM_t: %ld", sizeof(c));
#endif
            p = &cmd_data;
            p->nDiameter = (uint16_t)robotParamData.nDiameter;
            p->nWheelLength = (uint16_t)(robotParamData.nWheelLength * 1000.0); // m unit --> mm unit
            p->nGearRatio = (uint16_t)robotParamData.nGearRatio;

            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "D: %d, L: %d, R: %d", p->nDiameter, p->nWheelLength, p->nGearRatio);

            PutMdData(PID_ROBOT_PARAM, MID_MDUI, (const uint8_t *)p, sizeof(cmd_data)); // 247
        }

        byCntInitStep = SETTING_PARAM_STEP_PID_POSI_RESET;
        break;
    }

    case SETTING_PARAM_STEP_PID_POSI_RESET:
    {
        uint8_t dummy;

#if 1
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_POSI_RESET(PID NO: %d)", PID_POSI_RESET);
#endif

        dummy = 0;
        PutMdData(PID_POSI_RESET, robotParamData.nRMID, (const uint8_t *)&dummy, sizeof(dummy));

        byCntInitStep = SETTING_PARAM_STEP_PID_SLOW_START;
        break;
    }

    case SETTING_PARAM_STEP_PID_SLOW_START:
    {
        PID_SLOW_START_t cmd_data, *p;

#if 1
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_SLOW_START(PID NO: %d)", PID_SLOW_START);
#endif

        p = &cmd_data;
        p->value = robotParamData.nSlowstart;

        PutMdData(PID_SLOW_START, robotParamData.nRMID, (const uint8_t *)p, sizeof(cmd_data));

        byCntInitStep = SETTING_PARAM_STEP_PID_SLOW_DOWN;
        break;
    }

    case SETTING_PARAM_STEP_PID_SLOW_DOWN:
    {
        PID_SLOW_DOWN_t cmd_data, *p;

#if 1
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_SLOW_DOWN(PID NO: %d)", PID_SLOW_DOWN);
#endif

        p = &cmd_data;
        p->value = robotParamData.nSlowdown;

        PutMdData(PID_SLOW_DOWN, robotParamData.nRMID, (const uint8_t *)p, sizeof(cmd_data));

        byCntInitStep = SETTING_PARAM_STEP_PID_INV_SIGH_CMD;
        break;
    }

    case SETTING_PARAM_STEP_PID_INV_SIGH_CMD: // Left motor direction
    {
        uint8_t cmd_data;

#if 1
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_INV_SIGN_CMD(PID NO: %d)", PID_INV_SIGN_CMD);
#endif

        if (robotParamData.reverse_direction == 0)
        {
            cmd_data = 1;
        }
        else
        {
            cmd_data = 0;
        }

        PutMdData(PID_INV_SIGN_CMD, robotParamData.nRMID, (const uint8_t *)&cmd_data, 1);

        byCntInitStep = SETTING_PARAM_STEP_PID_INV_SIGH_CMD2;
        break;
    }

    case SETTING_PARAM_STEP_PID_INV_SIGH_CMD2: // Right motor direction
    {
        uint8_t cmd_data;

#if 1
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_INV_SIGN_CMD2(PID NO: %d)", PID_INV_SIGN_CMD2);
#endif

        if (robotParamData.reverse_direction == 0)
        {
            cmd_data = 0;
        }
        else
        {
            cmd_data = 1;
        }

        PutMdData(PID_INV_SIGN_CMD2, robotParamData.nRMID, (const uint8_t *)&cmd_data, 1);

        byCntInitStep = SETTING_PARAM_STEP_PID_USE_EPOSI;
        break;
    }

    case SETTING_PARAM_STEP_PID_USE_EPOSI:
    {
        uint8_t cmd_data;

#if 1
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_USE_POSI(PID NO: %d)", PID_USE_POSI);
#endif

        // Encoder function: Use the encoder only when using an in-wheel motor
        if (robotParamData.enable_encoder == 0)
        {                 // disable encoder
            cmd_data = 0; // hall sensor
        }
        else
        {                 // enable encoder
            cmd_data = 1; // encoder
        }

        PutMdData(PID_USE_POSI, robotParamData.nRMID, (const uint8_t *)&cmd_data, 1);

        byCntInitStep = SETTING_PARAM_STEP_PID_PPR;
        break;
    }

    case SETTING_PARAM_STEP_PID_PPR:
    {
        // Use the encoder only when using an in-wheel motor
        if (robotParamData.use_MDUI == 1 && robotParamData.enable_encoder == 1)
        { // Use only if you use MDUI
            PID_PPR_t cmd_data, *p;

#if 1
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "[SET] PID_PPR(PID NO: %d)", PID_PPR);
#endif
            p = &cmd_data;

            p->PPR = robotParamData.encoder_PPR;

            PutMdData(PID_PPR, robotParamData.nRMID, (const uint8_t *)&cmd_data, sizeof(PID_PPR_t));
        }

        byCntInitStep = SETTING_PARAM_STEP_DONE;

        if (pid_request_cmd_vel_count == 2)
        {
            fgInitsetting = INIT_SETTING_STATE_OK;
        }
        else
        {
            fgInitsetting = INIT_SETTING_STATE_ERROR;

            if (robotParamData.use_MDUI == 1)
            {
                RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "!!! Error RS232 interface !!!");
            }
            else
            {
                RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "!!! Error RS485 interface !!!");
            }
        }
        break;
    }

    default:
        break;
    }
}

void RequestRobotStatus(void)
{
    int nArray[5];
    uint8_t req_pid;
    int16_t *pGoalRPMSpeed;

    switch (byCntComStep)
    {
    case 0:
    {/*
        // ROS_INFO("REQ: PID_PNT_VEL_CMD & PID_PNT_MAIN_DATA");
        if (velCmdUpdateCount > 0)
        {
            velCmdUpdateCount = 0;

            PID_PNT_VEL_CMD_t pid_pnt_vel_cmd, *p;

            if (mdui_mdt_connection_state == true)
            {
                pGoalRPMSpeed = RobotSpeedToRPMSpeed(goal_cmd_speed, goal_cmd_ang_speed);
            }
            else
            {
                pGoalRPMSpeed[0] = 0;
                pGoalRPMSpeed[1] = 0;
            }

#if 1
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Goal %.2f, %.2f, RPM L:%d, R:%d", goal_cmd_speed, goal_cmd_ang_speed, pGoalRPMSpeed[0], pGoalRPMSpeed[1]);
#endif

            p = &pid_pnt_vel_cmd;
            p->enable_id1 = 1;
            p->rpm_id1 = pGoalRPMSpeed[0];
            p->enable_id2 = 1;c
            p->rpm_id2 = pGoalRPMSpeed[1];

            if (robotParamData.use_MDUI == 1)
            { // Use only if you use MDUI
                p->req_monitor_id = REQUEST_PID_ROBOT_MONITOR;
            }
            else
            {
                p->req_monitor_id = REQUEST_PNT_MAIN_DATA;
            }

            PutMdData(PID_PNT_VEL_CMD, robotParamData.nRMID, (const uint8_t *)&pid_pnt_vel_cmd, sizeof(pid_pnt_vel_cmd));

            pid_request_cmd_vel_count++;
        }
    */
        if (robotParamData.use_MDUI == 1)
        { // Use only if you use MDUI
            if (curr_pid_robot_monitor.byPlatStatus.bits.bEmerSW == 1)
            {
                byCntComStep = 3;
                break;
            }
        }

        if (reset_pos_flag == true || reset_alarm_flag == true)
        {
            byCntComStep = 3;
            break;
        }
        else
        {
            byCntComStep = 4;
            break;
        }
        break;
    }

    case 3:
    {
        if (robotParamData.use_MDUI == 1)
        { // Use only if you use MDUI
            if (curr_pid_robot_monitor.byPlatStatus.bits.bEmerSW == 1)
            {
                PID_PNT_TQ_OFF_t pid_pnt_tq_off, *p;

                pid_pnt_tq_off.enable_id1 = 1;
                pid_pnt_tq_off.enable_id2 = 1;
                pid_pnt_tq_off.req_monitor_id = REQUEST_PNT_MAIN_DATA;
                PutMdData(PID_PNT_TQ_OFF, robotParamData.nRMID, (const uint8_t *)&pid_pnt_tq_off, sizeof(pid_pnt_tq_off));
            }
        }

        if (reset_pos_flag == true)
        {
            uint8_t dummy;

            reset_pos_flag = false;

            dummy = 0;
            PutMdData(PID_POSI_RESET, robotParamData.nRMID, (const uint8_t *)&dummy, sizeof(dummy));
        }
        else if (reset_alarm_flag == true)
        {
            uint8_t cmd_pid;

            reset_alarm_flag = false;

            cmd_pid = CMD_ALARM_RESET;
            PutMdData(PID_COMMAND, robotParamData.nRMID, (const uint8_t *)&cmd_pid, 1);
        }

        byCntComStep = 0;
        break;
    }

    case 4:
    {
        uint8_t request_pid;

        if (robotParamData.use_MDUI == 0)
        {
            request_pid = PID_IO_MONITOR;

            RCLCPP_DEBUG(rclcpp::get_logger("md_robot_node"), "REQ: PID_IO_MONITOR");

            PutMdData(PID_REQ_PID_DATA, robotParamData.nRMID, (const uint8_t *)&request_pid, 1);
        }
        else
        {
            request_pid = PID_ROBOT_MONITOR2;

            RCLCPP_DEBUG(rclcpp::get_logger("md_robot_node"), "REQ: PID_ROBOT_MONITOR2");

            PutMdData(PID_REQ_PID_DATA, robotParamData.nRMID, (const uint8_t *)&request_pid, 1);
        }

        byCntComStep = 0;
        break;
    }

    default:
        byCntComStep = 0;
        break;
    }
}

void cmdVelCallBack(const geometry_msgs::msg::Twist::SharedPtr keyVel) // from turtlebot3_teleop_key node
{
    if (fgInitsetting == INIT_SETTING_STATE_OK)
    {
        velCmdRcvCount++;
        velCmdUpdateCount++;
        // 워치독: 명령 수신 시각 갱신.
        g_last_cmd_vel_time = std::chrono::steady_clock::now();
        g_cmd_vel_ever_received = true;

        goal_cmd_speed = keyVel->linear.x;
        goal_cmd_ang_speed = keyVel->angular.z;
        
        int16_t* rpm = RobotSpeedToRPMSpeed(goal_cmd_speed, goal_cmd_ang_speed);

	PID_PNT_VEL_CMD_t cmd;
	cmd.enable_id1 = 1;
	cmd.rpm_id1 = rpm[0];
	cmd.enable_id2 = 1;
	cmd.rpm_id2 = rpm[1];
	cmd.req_monitor_id = (robotParamData.use_MDUI == 1) ? REQUEST_PID_ROBOT_MONITOR : REQUEST_PNT_MAIN_DATA;

	PutMdData(PID_PNT_VEL_CMD, robotParamData.nRMID, (const uint8_t *)&cmd, sizeof(cmd));
    }
    return;
}

// 0 RPM 정지 프레임을 컨트롤러로 전송한다(cmdVelCallBack 의 전송과 동일 포맷).
void SendZeroVelocityCmd()
{
    PID_PNT_VEL_CMD_t cmd;
    cmd.enable_id1 = 1;
    cmd.rpm_id1 = 0;
    cmd.enable_id2 = 1;
    cmd.rpm_id2 = 0;
    cmd.req_monitor_id = (robotParamData.use_MDUI == 1) ? REQUEST_PID_ROBOT_MONITOR : REQUEST_PNT_MAIN_DATA;
    PutMdData(PID_PNT_VEL_CMD, robotParamData.nRMID, (const uint8_t *)&cmd, sizeof(cmd));
}

// 100ms 주기 워치독: cmd_vel(=cmd_vel_safe) 수신이 timeout 이상 끊기면
// 모터를 0 RPM 으로 강제한다. 상위(Nav2/안전 게이트)가 죽어 명령 발행이
// 멈춰도 로봇이 마지막 속도로 계속 달리는 것을 방지한다.
void CmdVelWatchdogCallback()
{
    if (fgInitsetting != INIT_SETTING_STATE_OK)
    {
        return;
    }
    if (!g_cmd_vel_ever_received)
    {
        return; // 아직 주행 명령을 한 번도 받지 않음
    }
    double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - g_last_cmd_vel_time).count();
    if (elapsed > g_cmd_vel_timeout_sec)
    {
        SendZeroVelocityCmd();
        goal_cmd_speed = 0;
        goal_cmd_ang_speed = 0;
    }
}

void resetPositionCallBack(const std_msgs::msg::Bool::SharedPtr reset_position_msg)
{
    if (reset_position_msg->data == 1)
    {
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Reset Position");
        reset_pos_flag = true;
    }
}

void resetAlarmCallBack(const std_msgs::msg::Bool::SharedPtr reset_alarm_msg)
{
    if (reset_alarm_msg->data == 1)
    {
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Reset Alarm");
        reset_alarm_flag = true;
    }
}

std::string serial_port;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv); // ROS2 초기화
    auto node = std::make_shared<rclcpp::Node>("md_robot_node");
    auto cmd_vel_pub = node->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    auto keyboard_sub = node->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, cmdVelCallBack);
    auto reset_position_sub = node->create_subscription<std_msgs::msg::Bool>(
        "reset_position", 10, resetPositionCallBack);
    auto reset_alarm_sub = node->create_subscription<std_msgs::msg::Bool>(
        "reset_alarm", 10, resetAlarmCallBack);

    int16_t *pGoalRPMSpeed;
    uint32_t serial_baudrate;

    reset_pos_flag = false;
    reset_alarm_flag = false;

    fgInitsetting = INIT_SETTING_STATE_NONE;


    node->declare_parameter("use_MDUI", 0);
    node->get_parameter("use_MDUI", robotParamData.use_MDUI);

    robotParamData.nIDPC = MID_REMOTE_PC; // Platform mini-PC ID
    robotParamData.nIDMDUI = MID_MDUI;    // MDUI ID
    robotParamData.nIDMDT = MID_MDT;      // MD750T, MD400T, MD200T ID

    RCLCPP_INFO(node->get_logger(), "----------------------------------");
    RCLCPP_INFO(node->get_logger(), " Version 2.6");
    RCLCPP_INFO(node->get_logger(), " 2024.07.11");
    RCLCPP_INFO(node->get_logger(), "----------------------------------");

    if (robotParamData.use_MDUI == 1)
    { // If using MDUI
        robotParamData.nRMID = robotParamData.nIDMDUI;
        RCLCPP_INFO(node->get_logger(), "----------------------------------");
        RCLCPP_INFO(node->get_logger(), " Using MDUI(RS232)");
        RCLCPP_INFO(node->get_logger(), "----------------------------------");
    }
    else
    {
        robotParamData.nRMID = robotParamData.nIDMDT;
        RCLCPP_INFO(node->get_logger(), "----------------------------------");
        RCLCPP_INFO(node->get_logger(), " Direct MDT(RS485)");
        RCLCPP_INFO(node->get_logger(), "----------------------------------");
    }
    // 나머지 파라미터도 ROS2 방식으로 선언 및 읽기
    node->declare_parameter("serial_port", std::string("ttymotor"));
    node->declare_parameter("serial_baudrate", 115200);
    node->declare_parameter("reverse_direction", 0);
    node->declare_parameter("maxrpm", 1000);
    node->declare_parameter("enable_encoder", 0);
    node->declare_parameter("slow_start", 300);
    node->declare_parameter("slow_down", 300);
    node->declare_parameter("wheel_length", 0.454);
    node->declare_parameter("reduction", 4.33);
    node->declare_parameter("wheel_radius", 0.0935);
    node->declare_parameter("encoder_PPR", 900);

    node->get_parameter("serial_port", serial_port);
    node->get_parameter("serial_baudrate", robotParamData.nBaudrate);
    node->get_parameter("reverse_direction", robotParamData.reverse_direction);
    node->get_parameter("maxrpm", robotParamData.nMaxRPM);
    node->get_parameter("enable_encoder", robotParamData.enable_encoder);
    node->get_parameter("slow_start", robotParamData.nSlowstart);
    node->get_parameter("slow_down", robotParamData.nSlowdown);
    node->get_parameter("wheel_length", robotParamData.nWheelLength);
    node->get_parameter("reduction", robotParamData.nGearRatio);
    node->get_parameter("wheel_radius", robotParamData.wheel_radius);
    node->get_parameter("encoder_PPR", robotParamData.encoder_PPR);

    robotParamData.nDiameter = (int)(robotParamData.wheel_radius * 2.0 * 1000.0); // nDiameter is (mm) unit

    // 퍼블리셔 생성 (ROS2)
    md_robot_message1_pub = node->create_publisher<md::msg::MdRobotMsg1>("md_robot_message1", 10);
    md_robot_message2_pub = node->create_publisher<md::msg::MdRobotMsg2>("md_robot_message2", 10);

    RCLCPP_INFO(node->get_logger(), "Serial port             : %s", serial_port.c_str());
    RCLCPP_INFO(node->get_logger(), "Baudrate                : %d bps", robotParamData.nBaudrate);
    RCLCPP_INFO(node->get_logger(), "Diameter(mm)            : %d", robotParamData.nDiameter);
    RCLCPP_INFO(node->get_logger(), "Wheel Radius(m)         : %f", robotParamData.wheel_radius);
    RCLCPP_INFO(node->get_logger(), "WheelLength(m)          : %f", robotParamData.nWheelLength);
    RCLCPP_INFO(node->get_logger(), "Reduction rate          : %f", robotParamData.nGearRatio);
    RCLCPP_INFO(node->get_logger(), "Max RPM                 : %d", robotParamData.nMaxRPM);
    if (robotParamData.reverse_direction == 0)
    {
        RCLCPP_INFO(node->get_logger(), "Robot direction         : Forward");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "Robot direction         : Reverse");
    }
    if (robotParamData.enable_encoder == 0)
    {
        RCLCPP_INFO(node->get_logger(), "motor position detection: hall sensor");
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "motor position detection: encoder");
        if (robotParamData.use_MDUI == 1)
        {
            RCLCPP_INFO(node->get_logger(), " PPR                    : %d", robotParamData.encoder_PPR);
        }
    }
    RCLCPP_INFO(node->get_logger(), "Slow start              : %d", robotParamData.nSlowstart);
    RCLCPP_INFO(node->get_logger(), "Slow down               : %d", robotParamData.nSlowdown);

    if (InitSerialComm() == -1)
    {
        return 1;
    }

    rclcpp::Rate init_loop_rate(10);
    auto start_time = node->now();
    rclcpp::Duration start_delay = rclcpp::Duration::from_seconds(0.5);
    double start_delay_sec = node->now().seconds();
    start_delay_sec += start_delay.seconds();

    //---------------------------------------------------------------------------------------------------------
    // Start delay: 0.5sec
    //---------------------------------------------------------------------------------------------------------
    while (rclcpp::ok())
    {
        if (node->now().seconds() >= start_delay_sec)
        {
            break;
        }
        ReceiveSerialData(node);
        rclcpp::spin_some(node);
        init_loop_rate.sleep();
    }
    
    byCntInitStep = SETTING_PARAM_STEP_PID_PNT_VEL_CMD;
    check_connection_retry_count = 0;
    fgInitsetting = INIT_SETTING_STATE_NONE;

    while (rclcpp::ok())
    {
        ReceiveSerialData(node);
        InitMotorParameter();
        if (fgInitsetting != INIT_SETTING_STATE_NONE)
        {
            break;
        }
        rclcpp::spin_some(node);
        init_loop_rate.sleep();
    }

    if (fgInitsetting == INIT_SETTING_STATE_OK)
    {
        RCLCPP_INFO(node->get_logger(), "[Init done]\r\n");
        mdui_mdt_connection_state = true;
        remote_pc_connection_state = false;
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "error.init ROBOT");
        return 1;
    }

    pid_request_cmd_vel_count = 0;
    byCntComStep = 0;

    rclcpp::Rate request_loop_rate(50); // 10Hz
    // 타이머 생성 (ROS2)
    auto vel_cmd_rcv_timeout = node->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(VelCmdRcvTimeoutCallback));

    // cmd_vel 워치독: 명령 끊김 시 0 RPM 강제(상위 노드/게이트 다운 대비).
    node->declare_parameter("cmd_vel_timeout_sec", 0.3);
    node->get_parameter("cmd_vel_timeout_sec", g_cmd_vel_timeout_sec);
    g_last_cmd_vel_time = std::chrono::steady_clock::now();
    auto cmd_vel_watchdog = node->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(CmdVelWatchdogCallback));
    RCLCPP_INFO(node->get_logger(),
        "cmd_vel watchdog: stop motors if no cmd for %.2fs", g_cmd_vel_timeout_sec);

    static bool old_mdui_mdt_connection_state = false;
    static bool old_remote_pc_connection_state = false;

    while (rclcpp::ok())
    {
        if (remote_pc_connection_state == false && old_remote_pc_connection_state == true)
        {
            RCLCPP_INFO(node->get_logger(), "Remote PC connection state: error!!!\r\n");
            old_remote_pc_connection_state = remote_pc_connection_state;
            pid_request_cmd_vel_count = 0;
        }
        else if (remote_pc_connection_state == true && old_remote_pc_connection_state == false)
        {
            RCLCPP_INFO(node->get_logger(), "Remote PC connection state: Ok\r\n");
            old_remote_pc_connection_state = remote_pc_connection_state;
            pid_request_cmd_vel_count = 0;
        }
        if (mdui_mdt_connection_state == false && old_mdui_mdt_connection_state == true)
        {
            if (robotParamData.use_MDUI == 1)
            {
                RCLCPP_INFO(node->get_logger(), "MDUI connection state: error!\r\n");
            }
            else
            {
                RCLCPP_INFO(node->get_logger(), "MDT connection state: error!\r\n");
            }
            old_mdui_mdt_connection_state = mdui_mdt_connection_state;
        }
        else if (mdui_mdt_connection_state == true && old_mdui_mdt_connection_state == false)
        {
            if (robotParamData.use_MDUI == 1)
            {
                RCLCPP_INFO(node->get_logger(), "MDUI connection state: Ok\r\n");
            }
            else
            {
                RCLCPP_INFO(node->get_logger(), "MDT connection state: Ok\r\n");
            }
            old_mdui_mdt_connection_state = mdui_mdt_connection_state;
        }
        ReceiveSerialData(node);
        RequestRobotStatus();
        rclcpp::spin_some(node);
        request_loop_rate.sleep();
    }
    
    RCLCPP_INFO(node->get_logger(), "[Shutdown] Publishing zero cmd_vel...");

    geometry_msgs::msg::Twist stop_msg;
    stop_msg.linear.x = 0.0;
    stop_msg.angular.z = 0.0;
    cmd_vel_pub->publish(stop_msg);

    rclcpp::sleep_for(std::chrono::milliseconds(100));
    
    rclcpp::shutdown();
    return 0;
}

void PubRobotRPMMessage(void) // This is the message used by default
{
    md_robot_message1_pub->publish(md_robot_msg_pid_pnt_main_data);
}

void PubRobotOdomMessage(void) // Use only when using MDUI
{
    md_robot_message2_pub->publish(md_robot_msg_pid_robot_monitor);
}
