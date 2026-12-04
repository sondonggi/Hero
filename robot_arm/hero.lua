HERO_IP = "192.168.1.5"
PORT = 7930
SOCK_NAME = "socket_0"
RECONNECT_MS = 3000

last_cmd = ""
proc_str = "init"

function showProc(msg)
    proc_str = msg
    RegisterVar("string", "proc_str")
end

function initComm()
    last_cmd = ""
    showProc("init")
end

function sendReady()
    SocketSendString("ready", SOCK_NAME, 0)
    showProc("ready")
end

function sendBusy()
    SocketSendString("busy", SOCK_NAME, 0)
    showProc("busy")
end

function sendDone()
    SocketSendString("done", SOCK_NAME, 0)
    showProc("done")
end

function sendError(msg)
    local text = "error," .. tostring(msg)
    SocketSendString(text, SOCK_NAME, 0)
    showProc(text)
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

-- 연결 시도 (pcall 미지원 환경용: API 직접 호출)
function connectHero()
    initComm()
    showProc("connecting")
    SocketOpen(HERO_IP, PORT, SOCK_NAME)
    showProc("connected")
end

function recvLine()
    local str = ""
    local retry = 0
    while retry < 1200 do
        str = SocketReadString(SOCK_NAME, 0)
        if type(str) == "string" and trimCmd(str) ~= "" then
            break
        end
        WaitMs(50)
        retry = retry + 1
    end

    str = trimCmd(str)
    RegisterVar("string", "str")
    last_cmd = str
    RegisterVar("string", "last_cmd")
    return str
end

-- Hero 명령 처리: "START" | "QUIT"
-- 반환: "start", "quit", "invalid", "disconnect"
function onCommand(str)
    str = trimCmd(str)
    if str == "" then
        return "disconnect"
    end

    local upper = string.upper(str)
    if upper == "QUIT" then
        showProc("quit")
        return "quit"
    end
    if upper == "START" then
        showProc("start")
        return "start"
    end

    sendError("invalid_cmd:" .. str)
    showProc("invalid")
    return "invalid"
end

function doWork()
    sendBusy()
    PTP(pick, 100, -1, 0)
    WaitMs(1000)
    PTP(place, 100, -1, 0)
    sendDone()
end

function main()
    while 1 do
        connectHero()

        while 1 do
            sendReady()
            local str = recvLine()
            local result = onCommand(str)

            if result == "quit" or result == "disconnect" then
                showProc("reconnect_wait")
                WaitMs(RECONNECT_MS)
                break
            end

            if result == "start" then
                doWork()
            end
        end
    end
end

main()
