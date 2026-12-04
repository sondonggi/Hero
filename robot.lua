ip="192.168.57.10"
port = 7930
sock_name = "socket_0"

dx,dy,dz,drx,dry,drz = 0,0,0,0,0,0
offset = 20
function main()
    -- 소켓 열기
    init()
    tcp = SocketOpen(ip, port,sock_name)
    while 1 do 
        SetToolDO(0,0,0,0)
        SetToolDO(1,0,0,0)
        PTP(cam11,100,-1,0)
        SocketSendString("ready", sock_name, 0)
        str = SocketReadString(sock_name,0)
        RegisterVar("string","str")
        parseCmd(str)
        if type(dz)~="number" then break end
        MoveTo(dx,dy,dz+10,drx,dry,drz,50)
        MoveTo(dx,dy,dz,drx,dry,drz,50)
        WaitMs(500)
        SetToolDO(1,1,0,0)
        WaitMs(2000)
        MoveTo(dx,dy,dz+50,drx,dry,drz,50)
        WaitMs(1000)
        --MoveTo(dx,dy+offset,dz,drx,dry,drz,15)
        SetToolDO(1,0,0,0)
        SetToolDO(0,1,0,0)
        WaitMs(1000)
        SetToolDO(0,0,0,0)
        --MoveTo(dx,dy,dz+50,drx,dry,drz,15)
        Lin(cam11,50,-1,0,0,0,100,200)
        if offset>0 then 
            offset = -20 
        else 
            offset = 20  
        end
    end 
end 
function init()
    token =  {"","","","","",  "","","","","",  ""}
    dx,dy,dz,drx,dry,drz = 0,0,0,0,0,0
    cmdstr = ""
end
-- 필요함수 정의
function parseCmd(str1)
  -- 커맨드 해석
  idx = 1
  iPos = 1
  slen = 0
  if type(str1)=="string" then
      slen = #str1
  end
  for i=1, slen do
    token[i] = string.sub(str1,i,i+1)
    if( string.sub(str1,i,i)==',') then
        token[idx] = string.sub(str1,iPos, i-1)
        idx = idx + 1
        iPos = i+1
    end
  end
  if idx>0 then
    token[idx] = string.sub(str1,iPos, slen)
  end
    dx = tonumber(token[1]) 
    dy = tonumber(token[2])
    dz = tonumber(token[3])
    drx = tonumber(token[4])
    dry = tonumber(token[5])
    drz = tonumber(token[6])
    RegisterVar("number","dx") -- 변수 값을 화면에 출력
    RegisterVar("number","dy")
    RegisterVar("number","dz")
    RegisterVar("number","drx")
    RegisterVar("number","dry")
    RegisterVar("number","drz")
end
-- 실행상태표시
proc_str = "ready"
function showProc(msg)
    proc_str=msg
    RegisterVar("string","proc_str") 
end
FZERO = 1e-6
R2D = 180.0/3.141592654
D2R = 3.141592654/180.0

function Rot2Rpy(Rot)
    local nx,ox,ax = Rot[1], Rot[2], Rot[3]
    local ny,oy,ay = Rot[4], Rot[5], Rot[6]
    local nz,oz,az = Rot[7], Rot[8], Rot[9]
    local pitch = math.asin(-nz)
    local cb = math.cos(pitch)
    local roll,yaw = 0,0
    if math.abs(cb)<FZERO then
        sb = math.sin(pitch)
        roll = 0
        yaw = math.atan2(ox*sb, oy)
    else
        yaw = math.atan2(ny/cb, nx/cb)
        roll = math.atan2(oz/cb, az/cb)
    end
    return roll*R2D, pitch*R2D, yaw*R2D
end
function Rpy2Rot(roll, pitch, yaw)
    local r = roll*D2R
    local b = pitch*D2R
    local a = yaw*D2R
    local ca,sa = math.cos(a), math.sin(a)
    local cb,sb = math.cos(b), math.sin(b)
    local cr,sr = math.cos(r), math.sin(r)
    local nx = ca*cb
    local ny = sa*cb
    local nz = -sb
    local ox = ca*sb*sr - sa*cr
    local oy = sa*sb*sr + ca*cr
    local oz = cb*sr
    local ax = ca*sb*cr + sa*sr
    local ay = sa*sb*cr - ca*sr
    local az = cb*cr
    return {nx, ox, ax, ny, oy, ay, nz, oz, az}
end

function MatMult(R0,R1)
    local Ra = {0,0,0,0,0,0,0,0,0}
    for i=1,3 do
        local row = (i-1)*3
        Ra[row+1] = R0[row+1]*R1[1] + R0[row+2]*R1[4] + R0[row+3]*R1[7]
        Ra[row+2] = R0[row+1]*R1[2] + R0[row+2]*R1[5] + R0[row+3]*R1[8]
        Ra[row+3] = R0[row+1]*R1[3] + R0[row+2]*R1[6] + R0[row+3]*R1[9]
    end
    return Ra
end

function FlipPose(rx0,ry0,rz0, phi)
    cp = math.cos(phi*D2R)
    sp = math.sin(phi*D2R)
    local R0 = Rpy2Rot(rx0,ry0,rz0)
    local R1 = {cp,-sp,0, sp,cp,0,0,0,1}
    local Ra = MatMult(R0,R1)
    local rx,ry,rz = Rot2Rpy(Ra)
    
    return rx,ry,rz
end

-- 직교좌표위치로 이동
function MoveTo(x,y,z,rx,ry,rz,spd)
    local spd = spd or 90
    local tool=GetActualTCPNum()
    local user=GetActualWObjNum()
    local q1,q2,q3,q4,q5,q6 = GetActualJointPosDegree()
    local desc_pos = {x,y,z,rx,ry,rz}
    local j_ref={q1,q2,q3,q4,q5,q6}
    local HasSolution = GetInverseKinHasSolution(0, desc_pos, j_ref)
    local j1,j2,j3,j4,j5,j6
    local x1,y1,z1,rx1,ry1,rz1 = x,y,z,rx,ry,rz
    if HasSolution==1 then
        j1,j2,j3,j4,j5,j6=GetInverseKin(0,x,y,z,rx,ry,rz,-1)
    else
        rx1,ry1,rz1 = FlipPose(rx,ry,rz,180)
        j1,j2,j3,j4,j5,j6=GetInverseKin(0,x,y,z,rx1,ry1,rz1,-1)
    end
    MoveL(j1,j2,j3,j4,j5,j6,x1,y1,z1,rx1,ry1,rz1, tool,user,spd,180,100,-1,0.0,0.0,0.0,0.0, 0,0, 0,0,0,0,0,0)
end
--여기에서부터 시작
main()