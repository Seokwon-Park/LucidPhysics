# LucidPhysics
Physics Engine For Daydream

DaydreamEngine용 3D 강체 물리 라이브러리입니다. 엔진을 include하지 않고 DaydreamMath와 DreamTL만 씁니다.

## 빌드

```
git submodule update --init
GenProjects.bat
```

`LucidPhysics.slnx`가 만들어집니다. DreamTL은 이 폴더 옆(`../DreamTL`)에 있어야 합니다.

## 지금 되는 것

- 강체 만들기와 지우기, 힘과 충격량, 고정 시간 간격으로 움직이기
- 모양 네 가지: 구, 박스, 캡슐, 볼록 다면체. 다면체는 점들만 넘겨도 만들어 준다. 바디 하나에 여러 개를 붙일 수 있다
- 모양의 질량, 관성, AABB, 한 방향으로 가장 먼 점(서포트) 계산
- 충돌과 쌓기: 마찰, 반발. 네 가지 모양이 모두 서로 부딪힌다
- 많은 물체: 움직이는 상자 트리로 부딪힐 수 있는 쌍만 골라낸다
- 조인트 다섯 가지: 볼(꺾임·비틀림 한계), 경첩(각도 한계, 모터), 슬라이더(거리 한계, 모터), 거리, 고정. 스프링처럼 출렁이게도 할 수 있다
- 잠자기: 멈춘 것끼리 한 묶음으로 잠들고, 건드리면 함께 깨어난다
- 빠른 물체: 얇은 벽을 뚫지 않는다. 움직이는 물체까지 살피려면 `BodyDesc::isBullet`을 켠다
- 질의: 레이캐스트(가장 가까운 것, 전부, 있는지만), 모양을 밀어 보기, 겹친 것 찾기
- 충돌 필터, 센서, 접촉 이벤트(닿음과 떨어짐). 센서는 Kinematic도 알아본다
- 이동과 회전을 월드 축마다 잠그기
- 만든 뒤에 설정 바꾸기: 중력, 바디 종류, 감쇠, 마찰, 반발, 밀도, 필터

쌍 찾기 속도는 `Build/Bin/Release/LucidPhysics.Tests/LucidPhysics.Tests.exe bench`로 잽니다.
