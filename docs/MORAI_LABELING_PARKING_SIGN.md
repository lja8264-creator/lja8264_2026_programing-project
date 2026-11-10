# MORAI_LABELING_FINAL과 사용자 주차장 표지판

사용 파일은 Downloads의 MORAI_LABELING_FINAL.zip과 MORAI_ParkingSign_Linux_26.R1.H3.zip이다.
압축 원본은 보존하고 workspace/external에 풀었다.

## 표지판 등록

대상은 Linux Simulator v.R1.260701.H3이다. 시나리오를 저장하고 Simulator만 종료한다.
Launcher는 열어둬도 된다. 설치 검사와 설치 명령:

```bash
cd /home/a/morai_ws
./install_morai_parking_sign.sh
./install_morai_parking_sign.sh --install
```

설치기는 번들 4개, 호환 DLL, Unity 시작 등록 두 파일을 백업한 뒤 반영한다.
다른 Extra 번들이 이미 있으면 중단한다. 출력된 백업 경로를 보관한다.
Simulator 재실행 후 객체 편집의 Extra 목록에서 parking_sign.obstacle을 선택해 배치한다.
표지판 크기는 폭 1.5m, 전체 높이 2.25m, 흰 바탕에 검정 P/PARKING 글씨다.
실제 배치 위치는 사용자가 정하며 설치로 시나리오에 자동 배치하지 않는다.

복구는 Simulator 종료 후 아래와 같이 실행한다.

```bash
./install_morai_parking_sign.sh --restore '/출력된/백업경로'
```

## 신호등·표지판 인식 화면

```bash
cd /home/a/morai_ws
./run_labeling_final.sh --check
./run_labeling_final.sh
```

동봉 traffic_light_best.pt 및 sign_best.pt를 사용한다. 신호등 클래스는 red, yellow,
green, left_only, left_and_green, red_yellow이며 표지판은 speed_110, parking이다.
기본 수신 포트는 원본과 같은 UDP 9202다. MORAI의 해당 카메라 UDP 전송을
이 PC 주소와 9202 포트로 맞춘다. 다른 포트는 --port로 지정한다.
예: `./run_labeling_final.sh --port 9092`. 동일 포트를 다른 수신 프로그램이
사용 중이면 함께 실행하지 않는다. 화면에서 q 또는 터미널 Ctrl+C로 종료한다.

원본 코드의 절대 모델 경로를 동봉 모델 상대경로로 바꾸었고, 신호등 추론은
표지판 테두리를 그리기 전 원본 영상으로 수행한다. --check는 창이나 UDP 수신기를
열지 않고 두 모델을 로드한 뒤 빈 영상 추론을 검증한다. 이 확인은 실제 표지판
검출률이나 실제 MORAI 배치 검증과 별개다.

이 프로그램은 인식 결과를 영상에 표시하는 원본 방식이다. ROS 제어 신호를
발행하지 않으며 기존 lattice의 신호 판단 소스 설정도 변경하지 않는다.
