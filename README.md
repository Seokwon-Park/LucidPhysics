# LucidPhysics
Physics Engine For Daydream

DaydreamEngine용 3D 강체 물리 라이브러리입니다. 엔진을 include하지 않고 DaydreamMath와 DreamSTL만 씁니다.

## 빌드

```
git submodule update --init
GenProjects.bat
```

`LucidPhysics.slnx`가 만들어집니다. DreamSTL은 이 폴더 옆(`../DreamSTL`)에 있어야 합니다.

## 지금 되는 것

- 강체 만들기와 지우기, 힘과 충격량, 고정 시간 간격으로 움직이기
- 모양 네 가지: 구, 박스, 캡슐, 볼록 다면체. 바디 하나에 여러 개를 붙일 수 있다
- 모양의 질량, 관성, AABB, 한 방향으로 가장 먼 점(서포트) 계산
- 충돌과 쌓기: 마찰, 반발. 구-구, 구-박스, 박스-박스만 된다

캡슐과 볼록 다면체는 아직 아무것과도 부딪히지 않습니다.
