-- =============================================================================
-- [FAIRINO FR5] HERO AMR 연동 v7 시퀀스 - Base 직교 좌표계 Pick & Place
-- [보정값(Pick) 및 Place 도킹 신호 분리형 안전 인터록 버전]
-- =============================================================================
-- 주요 개선사항 (v7 AMR 시퀀스 완벽 대응):
-- 1. [안전 필터링] 비-숫자 문자열(ERROR_TAG_NOT_FOUND 등) 수신 시 (0,0,0) 오동작 원천 차단
-- 2. [시퀀스 분리] Pick 동작과 Place 동작 분리:
--    - "PICK_1,off_x,off_y,off_yaw" 수신 -> Pick 1 수행 -> Home 복귀 -> "PICKING_DONE\n" 송신
--    - "PICK_2,off_x,off_y,off_yaw" 수신 -> Pick 2 수행 -> Home 복귀 -> "PICKING_DONE\n" 송신
--      (비전 측정이 끝난 뒤 이 한 줄만 오므로 Pick 은 보정값을 넣고 한 번만 실행된다)
--    - "DOCK_DONE_FOR_PLACE" 수신 -> Place 수행 -> 내려놓고 Home 복귀 -> "PLACE_DONE\n" 송신
-- Pick 2 는 티칭 포인트 Pre_Pick_2, Pick_Docking_2, Pick_2 가 등록되어 있어야 한다.
-- =============================================================================

PC_IP = "192.168.1.5"
PORT = 50000
SOCK_NAME = "socket_0"
RECONNECT_MS = 3000
last_cmd = ""
proc_str = "init"

function showProc(msg)
    proc_str = msg
    RegisterVar("string", "proc_str")
end

function sendReady()
    SocketSendString("ready\n", SOCK_NAME, 0)
    showProc("ready")
end

function sendBusy()
    SocketSendString("busy\n", SOCK_NAME, 0)
    showProc("working")
end

function sendPickingDone()
    SocketSendString("PICKING_DONE\n", SOCK_NAME, 0)
    showProc("picking_done")
end

function sendPlaceDone()
    SocketSendString("PLACE_DONE\n", SOCK_NAME, 0)
    showProc("place_done")
end

function trimCmd(str)
    if type(str) ~= "string" then
        return ""
    end
    str = string.gsub(str, "\r", "")
    str = string.gsub(str, "\n", "")
    str = string.gsub(str, "^%s+", "")
    str = string.gsub(str, "%s+$", "")
    return str
end

-- =============================================================================
-- [메시지 해석 및 안전 파싱 함수]
-- 1) "PICK_1,x,y,yaw" / "PICK_2,x,y,yaw" (정상 숫자 3개) -> "PICK_1" / "PICK_2", x, y, yaw
-- 2) "DOCK_DONE_FOR_PLACE"   -> "PLACE", 0, 0, 0
-- 3) "GRIPPER_OPEN" / "GRIPPER_CLOSE" -> "GRIPPER_OPEN" / "GRIPPER_CLOSE" (HMI 수동 열림/닫힘)
-- 4) 그 외 알 수 없는 문자열 -> "IGNORE", 0, 0, 0 (모션 금지)
-- =============================================================================
function parseMessage(str)
    if str == "GRIPPER_OPEN" or str == "GRIPPER_CLOSE" then
        return str, 0, 0, 0
    end
    if str == "DOCK_DONE_FOR_PLACE" or string.find(str, "PLACE") then
        return "PLACE", 0, 0, 0
    end

    local slot, x, y, yaw = str:match("^(PICK_[12]),([^,]+),([^,]+),([^,]+)$")
    if slot then
        local nx = tonumber(x)
        local ny = tonumber(y)
        local nyaw = tonumber(yaw)
        if nx and ny and nyaw then
            return slot, nx, ny, nyaw
        end
    end

    -- 숫자가 아니거나 알 수 없는 문자열은 무시(안전 대기)
    return "IGNORE", 0, 0, 0
end

-- [1] PC 소켓 서버에 1회만 안전하게 접속
function connectPC()
    showProc("connecting")
    SocketOpen(PC_IP, PORT, SOCK_NAME)
    showProc("connected")
end

-- [2] PC로부터 문자열 수신 대기
function recvLine()
    local str = ""
    while true do
        str = SocketReadString(SOCK_NAME, 0)
        if type(str) == "string" and trimCmd(str) ~= "" then
            break
        end
        WaitMs(50)
    end
    str = trimCmd(str)
    RegisterVar("string", "str")
    last_cmd = str
    RegisterVar("string", "last_cmd")
    return str
end

-- =============================================================================
-- [3-1. 1단계: Picking 시퀀스]
-- 오프셋 반영 -> 물건 잡기 -> 물건 잡은 채로 Home 복귀 -> "PICKING_DONE" 전송
-- Base 좌표 매핑: 카메라 X(좌우) -> Base Y(+off_x), 카메라 Y(전후) -> Base X(-off_y), Yaw -> Base Rz(-off_yaw)
-- =============================================================================
function executePickOnly(off_x, off_y, off_yaw)
    sendBusy()
    -- 그리퍼 활성화
    ActGripper(2, 1)

    -- 1) 작업 준비 자세
    --PTP(workingplace,100,-1,1(1작업좌표계2tool좌표3베이스좌표),x,y,0,0,0,yaw)
    PTP(For_Work, 100, -1, 0)

    -- 2) Pre_Pick 기준 위치 진입 (오프셋 0으로 진입)
    PTP(Pre_Pick, 30, -1, 0)
    WaitMs(300)

    -- 2-1) [시각적 확인용 분할 보정] 물건 상공(Pre_Pick)에서 단계별로 정렬 (Base 좌표계: offset_flag = 3)
    -- [1단계: 카메라 X 오프셋 보정 -> Base Y축 (+off_x)]
    PTP(Pre_Pick, 30, -1, 3, 0, off_x, 0, 0, 0, 0)
    WaitMs(500)
    -- [2단계: 카메라 Y(전후) 오프셋 보정 -> Base X축 (-off_y) 추가]
    PTP(Pre_Pick, 30, -1, 3, -off_y, off_x, 0, 0, 0, 0)
    WaitMs(500)
    -- [3단계: Yaw 회전 보정 -> Base Rz축 (-off_yaw) 추가]
    PTP(Pre_Pick, 30, -1, 3, -off_y, off_x, 0, 0, 0, -off_yaw)
    WaitMs(500)
    -- ※ (참고) 나중에 고속 동작 시에는 위 3줄 대신 아래 1줄만 사용하시면 됩니다:
    -- PTP(Pre_Pick, 30, -1, 2, 0, off_x, off_y, -off_yaw, 0, 0)

    -- 2-2) Pick_Docking 위치로 진입 (물건 바로 직전 도킹 위치로 Base 좌표 보정 이동)
    PTP(Pick_Docking, 30, -1, 3, -off_y, off_x, 0, 0, 0, -off_yaw)
    WaitMs(300)

    -- 3) Pick_Docking -> Pick 까지 직선 운동(Lin)으로 진입!
    Lin(Pick, 20, -1, 0, 3, -off_y, off_x, 0, 0, 0, -off_yaw, 0, 100, 200)

    -- 4) 그리퍼 잡기 동작
    MoveGripper(2, 100, 20, 20, 10000, 0, 0, 0, 0, 0)
    WaitMs(1000)

    -- 5) Pick -> Pick_Docking 까지 직선 운동(Lin)으로 안전 탈출!
    Lin(Pick_Docking, 30, -1, 0, 3, -off_y, off_x, 0, 0, 0, -off_yaw, 0, 100, 200)

    -- 5-1) Pre_Pick 상공으로 복귀
    PTP(Pre_Pick, 30, -1, 3, -off_y, off_x, 0, 0, 0, -off_yaw)

    -- 6) 물건을 잡은 상태로 For_Work 경유하여 Home 복귀
    PTP(For_Work, 100, -1, 0)
    PTP(Home, 100, -1, 0)

    -- ★ 핵심: 물건을 안전하게 잡고 Home에 도달했으므로 AMR에 주행 출발 신호 송신!
    sendPickingDone()
end

-- =============================================================================
-- [3-1-2. Pick 2 시퀀스]
-- executePickOnly 와 같은 동작을 Pick 2 티칭 포인트(Pre_Pick_2, Pick_Docking_2, Pick_2)로 수행
-- =============================================================================
function executePick2Only(off_x, off_y, off_yaw)
    sendBusy()
    ActGripper(2, 1)

    PTP(For_Work, 100, -1, 0)

    PTP(Pre_Pick_2, 30, -1, 0)
    WaitMs(300)

    PTP(Pre_Pick_2, 30, -1, 3, 0, off_x, 0, 0, 0, 0)
    WaitMs(500)
    PTP(Pre_Pick_2, 30, -1, 3, -off_y, off_x, 0, 0, 0, 0)
    WaitMs(500)
    PTP(Pre_Pick_2, 30, -1, 3, -off_y, off_x, 0, 0, 0, -off_yaw)
    WaitMs(500)

    PTP(Pick_Docking_2, 30, -1, 3, -off_y, off_x, 0, 0, 0, -off_yaw)
    WaitMs(300)

    Lin(Pick_2, 20, -1, 0, 3, -off_y, off_x, 0, 0, 0, -off_yaw, 0, 100, 200)

    MoveGripper(2, 100, 20, 20, 10000, 0, 0, 0, 0, 0)
    WaitMs(1000)

    Lin(Pick_Docking_2, 30, -1, 0, 3, -off_y, off_x, 0, 0, 0, -off_yaw, 0, 100, 200)

    PTP(Pre_Pick_2, 30, -1, 3, -off_y, off_x, 0, 0, 0, -off_yaw)

    PTP(For_Work, 100, -1, 0)
    PTP(Home, 100, -1, 0)

    sendPickingDone()
end

-- =============================================================================
-- [3-2. 2단계: Place 시퀀스]
-- AMR이 Place 장소 도착 후 "DOCK_DONE_FOR_PLACE" 수신 시 진입
-- Place 이동 -> 내려놓기 -> Home 복귀 -> "PLACE_DONE" 전송
-- =============================================================================
function executePlaceOnly()
    sendBusy()

    -- 1) Home에서 For_Work 경유하여 Place 위치로 이동
    PTP(For_Work, 100, -1, 0)
    PTP(Place, 30, -1, 0)

    -- 2) 그리퍼 열기 (물건 내려놓기)
    MoveGripper(2, 0, 20, 20, 10000, 0, 0, 0, 0, 0)
    WaitMs(1000)

    -- 3) For_Work 경유하여 안전하게 Home 복귀
    PTP(For_Work, 100, -1, 0)
    PTP(Home, 100, -1, 0)

    -- ★ Place 완료 통보
    sendPlaceDone()
end

-- =============================================================================
-- [메인 실행 함수]
-- =============================================================================
function main()
    -- 프로그램 시작 시 안전하게 Home으로 이동 및 그리퍼 초기화
    PTP(For_Work, 100, -1, 0)
    PTP(Home, 100, -1, 0)
    MoveGripper(2, 0, 20, 20, 10000, 0, 0, 0, 0, 0)

    while 1 do
        connectPC()
        while 1 do
            -- PC/AMR에 준비 완료 알림
            sendReady()

            -- 소켓 메시지 수신 대기
            local str = recvLine()
            if str == "quit" or str == "disconnect" then
                showProc("reconnect_wait")
                WaitMs(RECONNECT_MS)
                break
            end

            -- 메시지 안전 해석
            local cmd_type, off_x, off_y, off_yaw = parseMessage(str)

            if cmd_type == "PICK_1" then
                -- [1] "PICK_1,x,y,yaw": 보정값으로 Pick 1 수행하고 물건 든 채로 Home 대기
                executePickOnly(off_x, off_y, off_yaw)

            elseif cmd_type == "PICK_2" then
                executePick2Only(off_x, off_y, off_yaw)

            elseif cmd_type == "PLACE" then
                -- [2] Place 도킹 완료 신호 수신 시: Place 위치에 내려놓고 Home 복귀
                executePlaceOnly()

            elseif cmd_type == "GRIPPER_OPEN" then
                -- HMI 수동: 그리퍼 열림 (팔은 움직이지 않음)
                MoveGripper(2, 0, 20, 20, 10000, 0, 0, 0, 0, 0)
                showProc("gripper_open")

            elseif cmd_type == "GRIPPER_CLOSE" then
                -- HMI 수동: 그리퍼 닫힘 (팔은 움직이지 않음)
                MoveGripper(2, 100, 20, 20, 10000, 0, 0, 0, 0, 0)
                showProc("gripper_close")

            else
                -- [3] 이상한 문자열(ERROR_TAG_NOT_FOUND, MEASURE_DONE 등)은 모션 없이 안전 무시!
                showProc("ignored:" .. str)
            end
        end
    end
end

main()