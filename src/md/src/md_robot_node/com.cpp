///////////////////////////
// com.cpp

#include <ctime>

#include "md_robot_node/global.hpp"
#include "md_robot_node/main.hpp"
#include "md_robot_node/com.hpp"

#define MD_PROTOCOL_POS_PID 3
#define MD_PROTOCOL_POS_DATA_LEN 4
#define MD_PROTOCOL_POS_DATA_START 5

#define ENABLE_SERIAL_DEBUG 0

serial::Serial ser;

PID_PNT_MAIN_DATA_t curr_pid_pnt_main_data;
PID_IO_MONITOR_t curr_pid_io_monitor;
PID_ROBOT_MONITOR_t curr_pid_robot_monitor;
PID_ROBOT_MONITOR2_t curr_pid_robot_monitor2;

uint8_t serial_comm_rcv_buff[MAX_PACKET_SIZE];
uint8_t serial_comm_snd_buff[MAX_PACKET_SIZE];

extern uint32_t pid_response_receive_count;
extern uint32_t pid_request_cmd_vel_count;
extern INIT_SETTING_STATE_t fgInitsetting;
extern void MakeMDRobotMessage1(PID_PNT_MAIN_DATA_t *pData, std::shared_ptr<rclcpp::Node> node);
extern void MakeMDRobotMessage2(PID_ROBOT_MONITOR_t *pData, std::shared_ptr<rclcpp::Node> node);
extern void PubRobotOdomMessage(void);
extern void PubRobotRPMMessage(void);

extern std::string serial_port;

// input_signal 의 bit5/bit6 는 엔코더 A/B 상이라 모터가 도는 내내 뒤집힌다.
// 리미트 입력만 보려면 이 둘은 변화 판정에서 빼야 한다.
#define IO_ENCODER_BITS 0x60

static void ByteToBits(uint8_t value, char *out)
{
    for (int i = 0; i < 8; i++) {
        out[i] = (value & (0x80 >> i)) ? '1' : '0';
    }
    out[8] = '\0';
}

// USE_LIMIT_SW=1 이면 DIR / START_STOP 핀이 방향별 구동 허가 입력이 된다.
// 드라이버가 그 입력을 어떻게 보고 있는지 변화가 있을 때만 찍어서, 모터가
// 멈추는 순간 입력이 실제로 떨어졌는지(배선 문제) 아닌지(설정 문제)를 가른다.
void ReportIoMonitorChange(PID_IO_MONITOR_t *pData)
{
    static bool first = true;
    static uint8_t prev_input_signal;
    static uint8_t prev_input_switch;

    uint8_t signal = pData->input_signal & ~IO_ENCODER_BITS;

    if (!first &&
        signal == prev_input_signal &&
        pData->input_switch_sigal == prev_input_switch) {
        return;
    }

    char sig_bits[9];
    char sw_bits[9];
    ByteToBits(signal, sig_bits);
    ByteToBits(pData->input_switch_sigal, sw_bits);

    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm_now;
    localtime_r(&ts.tv_sec, &tm_now);

    RCLCPP_INFO(rclcpp::get_logger("md_robot_node"),
                "[IO] %02d:%02d:%02d.%03ld %s(0x%02X) DIR=%d START_STOP=%d RUN_BRAKE=%d switch=%s%s",
                tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec, ts.tv_nsec / 1000000,
                sig_bits, signal,
                (signal >> 2) & 1, (signal >> 4) & 1, (signal >> 3) & 1,
                sw_bits,
                first ? "  <- 초기값" : "");

    first = false;
    prev_input_signal = signal;
    prev_input_switch = pData->input_switch_sigal;
}

// Initialize serial communication in ROS
int InitSerialComm(void)
{
    std::string port;

    port = "/dev/" + serial_port;
    RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Serial port: %s", port.c_str());
    RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Serial baudrate: %d", robotParamData.nBaudrate);

    try
    {
        ser.setPort(port);
        ser.setBaudrate(robotParamData.nBaudrate);
        serial::Timeout to = serial::Timeout::simpleTimeout(2857); // 1667 when baud is 57600, 0.6ms
        ser.setTimeout(to);                                        // 2857 when baud is 115200, 0.35ms
        ser.open();
    }

    catch (serial::IOException &e)
    {
        printf("\r\n");
        RCLCPP_ERROR(rclcpp::get_logger("md_robot_node"), "Unable to open port\r\n");
        return -1;
    }

    if (ser.isOpen())
    {
        printf("\r\n");
        RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "*Serial port open succes!\r\n");
        return 1;
    }
    else
    {
        return -1;
    }
}

uint16_t CalCheckSum(uint8_t *pData, uint16_t length)
{
    uint16_t sum;

    sum = 0;
    for (int i = 0; i < length; i++)
    {
        sum += *pData++;
    }

    sum = ~sum + 1; // check sum

    return sum;
}

int PutMdData(PID_CMD_t pid, uint16_t rmid, const uint8_t *pData, uint16_t length)
{
    uint8_t *p;
    uint16_t len;

    len = 0;
    serial_comm_snd_buff[len++] = rmid;
    serial_comm_snd_buff[len++] = robotParamData.nIDPC;
    serial_comm_snd_buff[len++] = 1;
    serial_comm_snd_buff[len++] = (uint8_t)pid;
    serial_comm_snd_buff[len++] = length;

    p = (uint8_t *)&serial_comm_snd_buff[len];
    memcpy((char *)p, (char *)pData, length);
    len += length;

    serial_comm_snd_buff[len++] = CalCheckSum(serial_comm_snd_buff, len);

    if (ser.isOpen() == true)
    {
        ser.write(serial_comm_snd_buff, len);
    }

    return 1;
}

int MdReceiveProc(std::shared_ptr<rclcpp::Node> node) // save the identified serial data to defined variable according to PID NUMBER data
{
    uint8_t *pRcvBuf;
    uint8_t *pRcvData;
    uint8_t byRcvPID;
    uint8_t byRcvDataSize;

    pRcvBuf = serial_comm_rcv_buff;

    byRcvPID = pRcvBuf[MD_PROTOCOL_POS_PID];
    byRcvDataSize = pRcvBuf[MD_PROTOCOL_POS_DATA_LEN];
    pRcvData = &pRcvBuf[MD_PROTOCOL_POS_DATA_START];

    switch (byRcvPID)
    {
    case PID_IO_MONITOR: // 194
    {
        RCLCPP_DEBUG(rclcpp::get_logger("md_robot_node"), "RCV: PID_IO_MONITOR: %d, %d", byRcvDataSize, (int)sizeof(PID_IO_MONITOR_t));
        memcpy((char *)&curr_pid_io_monitor, (char *)pRcvData, sizeof(PID_IO_MONITOR_t));
        RCLCPP_DEBUG(rclcpp::get_logger("md_robot_node"), "Inout voltage: %d", curr_pid_io_monitor.input_voltage);
        ReportIoMonitorChange(&curr_pid_io_monitor);
        break;
    }

    case PID_ROBOT_MONITOR2:
    {
        RCLCPP_DEBUG(rclcpp::get_logger("md_robot_node"), "RCV: PID_ROBOT_MONITOR2: %d, %d", byRcvDataSize, (int)sizeof(PID_ROBOT_MONITOR2_t));
        memcpy((char *)&curr_pid_robot_monitor2, (char *)pRcvData, sizeof(PID_ROBOT_MONITOR2_t));
        RCLCPP_DEBUG(rclcpp::get_logger("md_robot_node"), "Inout voltage: %d", curr_pid_robot_monitor2.sVoltIn);
        break;
    }

    case PID_PNT_MAIN_DATA: // 210
    {
        if (byRcvDataSize == sizeof(PID_PNT_MAIN_DATA_t))
        {
            RCLCPP_DEBUG(rclcpp::get_logger("md_robot_node"), "RCV: PID_PNT_MAIN_DATA: %d, %d", byRcvDataSize, (int)sizeof(PID_PNT_MAIN_DATA_t));

            pid_response_receive_count++;
            pid_request_cmd_vel_count = 2;

            memcpy((char *)&curr_pid_pnt_main_data, (char *)pRcvData, sizeof(PID_PNT_MAIN_DATA_t));

            MakeMDRobotMessage1(&curr_pid_pnt_main_data, node);

            PubRobotRPMMessage();
        }
        break;
    }

    case PID_ROBOT_MONITOR: // 253
    {
        if (byRcvDataSize == sizeof(PID_ROBOT_MONITOR_t))
        {
            pid_response_receive_count++;
            pid_request_cmd_vel_count = 2;

            memcpy((char *)&curr_pid_robot_monitor, (char *)pRcvData, sizeof(PID_ROBOT_MONITOR_t));
#if 1
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.lTempPosi_x);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.lTempPosi_y);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.sTempTheta);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.battery_percent);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.byUS1);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.byUS2);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.byUS3);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.byUS4);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "0x%x", (uint8_t)curr_pid_robot_monitor.byPlatStatus.val);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.linear_velocity);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "%d", curr_pid_robot_monitor.angular_velocity);
            RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), " ");
#endif

            if (robotParamData.use_MDUI == 1)
            { // If using MDUI
                MakeMDRobotMessage2(&curr_pid_robot_monitor, node);

                PubRobotOdomMessage();
            }
        }
        break;
    }

    case PID_ROBOT_PARAM: // 247
    {
        if (byRcvDataSize == sizeof(PID_ROBOT_PARAM_t))
        {
            PID_ROBOT_PARAM_t *p;

            p = (PID_ROBOT_PARAM_t *)pRcvData;
#if 0
                RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Diameter: %d", p->nDiameter);
                RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Wheel Length: %d", p->nWheelLength);
                RCLCPP_INFO(rclcpp::get_logger("md_robot_node"), "Gear Ratio: %d", p->nGearRatio);
#endif
        }
        break;
    }

    default:
        break;
    }
    return 1;
}

int AnalyzeReceivedData(uint8_t byArray[], uint8_t byBufNum, std::shared_ptr<rclcpp::Node> node) // Analyze the communication data
{
    uint8_t i, j;
    uint8_t data;
    static uint8_t byChkSec;
    static long lExStampSec, lExStampNsec;
    static uint32_t byPacketNum;
    static uint32_t rcv_step;
    static uint8_t byChkSum;
    static uint16_t byMaxDataNum;
    static uint16_t byDataNum;

    if (byPacketNum >= MAX_PACKET_SIZE)
    {
        rcv_step = 0;
        byPacketNum = 0;

        return 0;
    }

    for (j = 0; j < byBufNum; j++)
    {
        data = byArray[j];
#if (ENABLE_SERIAL_DEBUG == 1)
        printf("%02x(%3d) ", data, data);
#endif
        switch (rcv_step)
        {
        case 0: // Put the reading machin id after checking the data
            if (data == robotParamData.nIDPC)
            {
                byPacketNum = 0;
                byChkSum = data;
                serial_comm_rcv_buff[byPacketNum++] = data;

                rcv_step++;
            }
            else
            {
                byPacketNum = 0;
#if (ENABLE_SERIAL_DEBUG == 1)
                RCLCPP_INFO(node->get_logger(), "received ID: %d(0x%02x)", data, data);
                RCLCPP_INFO(node->get_logger(), "error.ser: %s, %d", __FILE__, __LINE__);
#endif
            }
            break;

        case 1: // Put the transmitting machin id after checking the data
            if ((data == robotParamData.nIDMDUI) || (data == robotParamData.nIDMDT))
            {
                byChkSum += data;
                serial_comm_rcv_buff[byPacketNum++] = data;

                rcv_step++;
            }
            else
            {
                rcv_step = 0;
                byPacketNum = 0;
#if (ENABLE_SERIAL_DEBUG == 1)
                RCLCPP_INFO(node->get_logger(), "error.ser: %s, %d", __FILE__, __LINE__);
#endif
            }
            break;

        case 2: // Check ID
            if (data == 1 || data == ID_ALL)
            {
                byChkSum += data;
                serial_comm_rcv_buff[byPacketNum++] = data;

                rcv_step++;
            }
            else
            {
                rcv_step = 0;
                byPacketNum = 0;
#if (ENABLE_SERIAL_DEBUG == 1)
                RCLCPP_INFO(node->get_logger(), "error.ser: %s, %d", __FILE__, __LINE__);
#endif
            }
            break;

        case 3: // Put the PID number into the array
            byChkSum += data;
            serial_comm_rcv_buff[byPacketNum++] = data;

            rcv_step++;
            break;

        case 4: // Put the DATANUM into the array
            byChkSum += data;
            serial_comm_rcv_buff[byPacketNum++] = data;

            byMaxDataNum = data;
            byDataNum = 0;

            rcv_step++;
            break;

        case 5: // Put the DATA into the array
            byChkSum += data;
            serial_comm_rcv_buff[byPacketNum++] = data;

            if (++byDataNum >= MAX_DATA_SIZE)
            {
                rcv_step = 0;
#if (ENABLE_SERIAL_DEBUG == 1)
                RCLCPP_INFO(node->get_logger(), "error.ser: %s, %d", __FILE__, __LINE__);
#endif
                break;
            }

            if (byDataNum >= byMaxDataNum)
            {
                rcv_step++;
            }
            break;

        case 6: // Put the check sum after Checking checksum
            byChkSum += data;
            serial_comm_rcv_buff[byPacketNum++] = data;

            if (byChkSum == 0)
            {
#if (ENABLE_SERIAL_DEBUG == 1)
                printf("\r\n");
#endif
                MdReceiveProc(node); // save the identified serial data to defined variable
            }
            else
            {
                RCLCPP_INFO(node->get_logger(), "Error.Checksum");
            }

            byPacketNum = 0;

            rcv_step = 0;
            break;

        default:
            rcv_step = 0;
            break;
        }
    }
    return 1;
}

int ReceiveSerialData(std::shared_ptr<rclcpp::Node> node) // Analyze the communication data
{
    uint8_t byRcvBuf[250];
    uint8_t byBufNumber;

    static uint8_t tempBuffer[250];
    static uint8_t tempLength;

    byBufNumber = ser.available();
    if (byBufNumber != 0)
    {
        if (byBufNumber > sizeof(byRcvBuf))
        {
            byBufNumber = sizeof(byRcvBuf);
        }

        ser.read(byRcvBuf, byBufNumber);

        memcpy(tempBuffer, byRcvBuf, byBufNumber);
        tempLength = byBufNumber;

        AnalyzeReceivedData(tempBuffer, tempLength, node);
    }

    return 1;
}

/////////////// the end of file
