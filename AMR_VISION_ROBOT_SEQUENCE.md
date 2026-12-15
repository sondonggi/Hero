# HERO AMR - 비전 PC - FAIRINO FR5 협동로봇 전주기 연동 시퀀스 규격서

본 문서는 **HERO AMR (2륜 차동 구동)**, **Intel RealSense D435i 기반 비전 시스템 (비전 PC)**, 그리고 **FAIRINO FR5 협동로봇** 간의 실시간 TCP 소켓 통신 프로토콜과 Pick & Place 전주기 동작 시퀀스를 정의합니다.

---

## 🌐 1. 네트워크 및 통신 기본 사양

* **통신 방식:** TCP/IP 소켓 통신 (Single Port Multi-Client 허브 방식)
* **비전 PC 역할:** **소켓 서버 (Socket Server)**
  * IP: `192.168.1.78` (또는 비전 PC IP)
  * Port: `50000` (`0.0.0.0` 바인딩)
* **클라이언트 (Clients):**
  1. `HERO AMR` (도킹 신호 송신 및 완료 신호 수신)
  2. `FAIRINO FR5 로봇 제어기` (오프셋 수신 및 모션 완료 송신)
* **패킷 규격:** ASCII 문자열, 모든 패킷 끝은 개행 문자(`\n`) 필수

---

## 🔄 2. 전체 통신 및 동작 시퀀스 다이어그램

```mermaid
sequenceDiagram
    autonumber
    participant AMR as HERO AMR (Jetson)
    participant Vision as 비전 PC (Python Server)
    participant Robot as FAIRINO FR5 (Lua Script)

    Note over AMR,Robot: [1단계: 부팅 및 통신 연결]
    Vision->>Vision: 포트 50000 서버 대기 & reference_config.json 로드
    Robot->>Vision: TCP 소켓 접속 (connectPC)
    Robot->>Vision: "ready\n" (초기화 완료 통보)
    AMR->>Vision: TCP 소켓 접속

    Note over AMR,Robot: [2단계: 도킹 및 Picking 시퀀스 (정밀 비전 보정)]
    AMR->>AMR: 거치대 앞 도킹 정차 완료
    AMR->>Vision: "DOCK_DONE_FOR_PICK_1\n" 또는 "DOCK_DONE_FOR_PICK_2\n"
    Note over Vision: [인터록] 도킹 신호는 로봇에 중계하지 않음<br/>3초 내 AprilTag 탐색 & 1초간 30프레임 정밀 측정
    Vision->>Vision: 레버암(98mm) & 16종 게인 보간 오프셋 산출
    Vision->>Robot: "PICK_n,off_x,off_y,off_yaw\n" 한 줄 (예: "PICK_1,3.25,-1.10,0.85\n")
    Robot->>Vision: "busy\n"
    Note over Robot: [Base 직교 좌표계 보정 모션]<br/>Pre_Pick -> Pick_Docking -> Lin(Pick) 파지 -> Home 복귀
    Robot->>Vision: "PICKING_DONE\n" (Pick 1/2 공통)
    Vision->>AMR: "PICKING_DONE\n" (중계 브로드캐스트)
    AMR->>AMR: 물건 파지 확인 -> Place 장소로 주행 출발

    Note over AMR,Robot: [3단계: Place 시퀀스 (적재/내려놓기)]
    AMR->>AMR: Place 스테이션 도킹 정차 완료
    AMR->>Vision: "DOCK_DONE_FOR_PLACE\n"
    Vision->>Robot: "DOCK_DONE_FOR_PLACE\n" (즉시 바이패스 중계)
    Robot->>Vision: "busy\n"
    Note over Robot: [Place 모션]<br/>Home -> For_Work -> Place -> 그리퍼 열기 -> Home 복귀
    Robot->>Vision: "PLACE_DONE\n"
    Vision->>AMR: "PLACE_DONE\n" (중계 브로드캐스트)
    AMR->>AMR: 적재 완료 확인 -> 1 사이클 완료
```

---

## 📑 3. 단계별 상세 동작 흐름

### Phase 1. 시스템 초기화 (Init Phase)
1. **비전 PC (`apriltag_detect_v7_amr.py`):**
   * 포트 `50000`에서 백그라운드 소켓 서버 구동.
   * [reference_config.json](file:///C:/Users/junhyeong.kim/Desktop/Git/realsense_apriltag_offset_picking/reference_config.json)을 읽기 전용(Read-Only)으로 불러와 기준 3D Pose 확정.
   * RealSense D435i 스트림 가동 (1280x720 30FPS) 및 대기 HUD 표시 (`WAITING FOR AMR`).
2. **FAIRINO FR5 로봇 (`Fairino_Base_v7.txt`):**
   * 로봇 프로그램 시작 시 `For_Work` 경유하여 `Home` 위치 정렬.
   * 그리퍼 초기 개방 (`MoveGripper(2, 0, ...)`).
   * `connectPC()` 실행하여 비전 PC에 클라이언트로 접속.
   * 접속 완료 후 비전 PC로 `"ready\n"` 전송 후 소켓 대기.

---

### Phase 2. Picking 시퀀스 (AprilTag 3D 비전 보정 파지)

| 순서 | 송신자 $\to$ 수신자 | 전송 메시지 | 상세 동작 설명 |
| :---: | :---: | :---: | :--- |
| **2-1** | **AMR $\to$ 비전 PC** | `DOCK_DONE_FOR_PICK_1\n` / `DOCK_DONE_FOR_PICK_2\n` | AMR이 거치대 도킹 정차를 완료하고 비전 측정을 요청. 노드의 work_job(`pick_1`/`pick_2`)에 따라 번호가 붙음. |
| **2-2** | **비전 PC 내부** | *(로봇 중계 차단)* | **[안전 인터록]** 도킹 신호는 로봇에 전달하지 않음. 태그를 못 찾으면 로봇에는 PICK_n 도 오프셋도 가지 않음. |
| **2-3** | **비전 PC 내부** | *(1초 정밀 측정)* | 3초 이내에 AprilTag 탐색 $\to$ 인식 즉시 **1초간(30프레임) 누적 샘플링**. 이상치를 제거한 Robust Mean 좌표 확정. |
| **2-4** | **비전 PC 내부** | *(3D 오프셋 계산)* | • $dYaw = Yaw_1 - Yaw_0$ 계산<br/>• 거치대 레버 암($TAG\_TO\_PICK\_DX=6.0, DZ=-98.0$) 2D 회전 반영<br/>• 16종 각도별 최적 게인 룩업 테이블 적용 $\to$ `true_off_X`, `true_off_Y` 확정 |
| **2-5** | **비전 PC $\to$ 로봇** | `PICK_n,off_x,off_y,off_yaw\n`<br>(예: `PICK_1,3.25,-1.10,0.85\n`) | 개소(PICK_1/PICK_2)와 3차원 보정값을 한 줄로 전송. 로봇은 이 한 줄로 해당 개소 Pick 을 한 번 실행. |
| **2-6** | **로봇 $\to$ 비전 PC** | `busy\n` | 로봇이 오프셋 수신 확인 및 모션 작업 돌입 알림. |
| **2-7** | **로봇 내부** | *(정밀 Picking 모션)* | **Base 직교 좌표계 (`offset_flag = 3`) 적용:**<br>1) `PTP(Pre_Pick)`: Base Y축(`+off_x`), Base X축(`-off_y`), Base Rz축(`-off_yaw`) 정렬<br>2) `PTP(Pick_Docking)` 진입<br>3) `Lin(Pick)`: 직선으로 물건 정중앙 진입 후 그리퍼 닫기 (`MoveGripper(2, 100, ...)`), 1초 대기<br>4) `Lin(Pick_Docking)`: 직선으로 안전 탈출<br>5) `For_Work` 경유하여 **물건을 든 채로 `Home` 복귀** |
| **2-8** | **로봇 $\to$ 비전 PC** | `PICKING_DONE\n` (Pick 1/2 공통) | 물건을 안전하게 잡고 Home에 도달했음을 통보. |
| **2-9** | **비전 PC $\to$ AMR** | `PICKING_DONE\n` | 로봇의 완료 신호를 AMR로 즉시 중계. AMR은 이를 받고 다음 목적지(Place)로 주행 출발! |

---

### Phase 3. Place 시퀀스 (목적지 적재 / 내려놓기)

Place 스테이션은 기구 정위치에 내려놓기만 하면 되므로 비전 측정을 생략하고 즉시 바이패스합니다.

| 순서 | 송신자 $\to$ 수신자 | 전송 메시지 | 상세 동작 설명 |
| :---: | :---: | :---: | :--- |
| **3-1** | **AMR $\to$ 비전 PC** | `DOCK_DONE_FOR_PLACE\n` | AMR이 목적지 도킹 정차를 완료하고 내려놓기 요청. |
| **3-2** | **비전 PC $\to$ 로봇** | `DOCK_DONE_FOR_PLACE\n` | 비전 PC가 신호를 받는 즉시 로봇으로 패스스루 중계 (`_broadcast_except`). |
| **3-3** | **로봇 $\to$ 비전 PC** | `busy\n` | 로봇이 신호 수신 확인 및 모션 작업 돌입 알림. |
| **3-4** | **로봇 내부** | *(Place 모션)* | 1) `Home` $\to$ `For_Work` $\to$ `Place` 위치로 이동<br/>2) 그리퍼 개방 (`MoveGripper(2, 0, ...)`, 1초 대기)<br/>3) `For_Work` 경유하여 `Home` 복귀 |
| **3-5** | **로봇 $\to$ 비전 PC** | `PLACE_DONE\n` | 물건을 내려놓고 로봇이 안전하게 Home에 복귀 완료 통보. |
| **3-6** | **비전 PC $\to$ AMR** | `PLACE_DONE\n` | 비전 PC가 AMR로 신호 중계. AMR은 1사이클 작업을 성공적으로 종료! |

---

## 🛡️ 4. 예외 상황 및 안전 인터록 (Safety Interlock)

1. **AprilTag 인식 실패 (3초 타임아웃):**
   * AMR 도킹 신호(`DOCK_DONE_FOR_PICK`) 수신 후 **3초 이내에 태그가 인식되지 않으면**:
     * 비전 PC $\to$ AMR/로봇: `ERROR_TAG_NOT_FOUND\n` 전송
     * 로봇은 모션을 일체 수행하지 않고 안전 대기 (`ignored: ERROR_TAG_NOT_FOUND`)
2. **기준점(Ref Pose) 부재 에러:**
   * `reference_config.json`이 로드되지 않은 상태에서 도킹 신호 수신 시:
     * 비전 PC $\to$ `ERROR_NO_REFERENCE\n` 전송
3. **로봇의 비-숫자 패킷 방어 파서 (`parseMessage`):**
   * 로봇은 쉼표 2개와 온전한 숫자 3개(`nx, ny, nyaw`) 또는 `DOCK_DONE_FOR_PLACE` 외의 어떤 알 수 없는 문자열이 들어와도 모터를 구동하지 않고 `IGNORE` 처리합니다.
4. **로봇 조기 출발 방지 인터록:**
   * 비전 PC는 AMR의 도킹 신호(`DOCK_DONE_FOR_PICK`)를 로봇에 전달하지 않고 자신이 소비하므로, 비전 측정이 끝나기도 전에 로봇이 오프셋 0으로 튀어나가는 사고를 100% 원천 차단합니다.

---

## 📌 5. 소켓 통신 전문 요약표 (Packet Cheat-Sheet)

| 패킷 문자열 | 발신자 | 수신자 | 용도 |
| :--- | :---: | :---: | :--- |
| **`ready\n`** | 로봇 | 비전 PC | 로봇 부팅 완료 및 작업 준비 완료 보고 |
| **`DOCK_DONE_FOR_PICK_1\n`** / **`DOCK_DONE_FOR_PICK_2\n`** | AMR | 비전 PC | AMR 파지 위치 정차 완료 $\to$ 1초 비전 측정 트리거 |
| **`PICK_n,x.xx,y.yy,yaw.yy\n`** | 비전 PC | 로봇 | 개소 + 확정된 Base 직교 좌표계 3D 오프셋 (이 한 줄로 Pick 1회 실행) |
| **`busy\n`** | 로봇 | 비전 PC | 로봇이 모션 동작 중임을 알림 |
| **`PICKING_DONE\n`** | 로봇 $\to$ 비전 | 비전 $\to$ AMR | 파지 완료 및 로봇 Home 복귀 완료 $\to$ AMR 주행 허가 |
| **`DOCK_DONE_FOR_PLACE\n`** | AMR $\to$ 비전 | 비전 $\to$ 로봇 | AMR 적재 위치 정차 완료 $\to$ 로봇 Place 모션 실행 |
| **`PLACE_DONE\n`** | 로봇 $\to$ 비전 | 비전 $\to$ AMR | 적재 완료 및 로봇 Home 복귀 완료 $\to$ 사이클 종료 |
| **`ERROR_TAG_NOT_FOUND\n`**| 비전 PC | AMR / 로봇 | 3초간 태그 미발견 시 에러 알림 및 모션 차단 |
