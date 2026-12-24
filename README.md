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
- 구와 박스의 질량, 관성 계산

충돌은 아직 없습니다.
