# MuJoCo 접촉 실험실 · 밀기에서 집기까지

**Windows 핸드아웃 | MuJoCo 3.3.7 · Python 3.12 · PowerShell**

그리퍼가 상자를 꽉 누르고 있다. 그런데 손을 올리자 상자는 테이블에 그대로 남는다. 어느 접촉점이 사라졌고, 그 직전에 누가 상자의 무게를 받치고 있었을까? 이 교재의 마지막에는 한 줄의 CSV로 그 질문에 답한다.

![같은 동작으로 잡았을 때와 미끄러졌을 때의 MuJoCo 화면](images/grasp.jpg)

왼쪽은 두 패드가 닫힌 순간이다. 가운데와 오른쪽에서는 같은 높이 명령을 보냈다. 세 장 모두 교재 모델을 실제로 계산해 렌더링한 화면이다.

| 진행 | 직접 손으로 만들 것 | 완료 증거 |
|---|---|---|
| 1–2장 | 작업 폴더, 탁자와 상자, 접촉 검사기 | geom 이름 두 개와 접촉 거리 |
| 3–5장 | 슬라이드 관절 네 개, 위치 명령, 접촉력 측정기 | 패드별 법선력과 월드 수직력 |
| 6–8장 | 실행 루프, 밀기와 집기 기록 | 같은 초기 상태에서 얻은 세 CSV |
| 9–11장 | 마찰 비교, 힘 피드백, 독립 과제 | 관찰 → 수치 → 해석이 담긴 실험 노트 |

[인쇄용 PDF](workbook-ko.pdf)

모든 작성 대상은 `practice`에 둔다. 완성 코드는 [solution](solution)에 있다. 각 장의 예측을 먼저 적고, 작성한 파일이 실행되지 않을 때 완성 코드와 대조한다.

## 1장 · 작업대를 준비한다

기존 교재와 같은 레포의 새 폴더를 사용한다. 아래는 지금 사용 중인 PC 경로다. 레포 폴더의 .venv에 이미 MuJoCo를 설치했다면 그대로 쓴다.

```powershell
cd "E:\Projects\Simulator\Simulator_Study"
git pull --ff-only
cd windows-mujoco-contact
New-Item -ItemType Directory -Force practice
..\.venv\Scripts\python.exe -c "import mujoco; print(mujoco.__version__)"
```

**성공 기준**　3.3.7이 출력된다. 가상환경이 없는 새 PC에서는 현재 폴더에서 아래 두 줄을 먼저 실행한다.

```powershell
py -3.12 -m venv ..\.venv
..\.venv\Scripts\python.exe -m pip install mujoco==3.3.7
```

모든 PowerShell 명령은 **windows-mujoco-contact 안에서** 실행한다. `..`는 부모 폴더인 Simulator_Study, `practice\`는 현재 폴더 아래에 직접 만들 실습 파일을 가리킨다.

```text
Simulator_Study/
  .venv/
  windows-mujoco-contact/       ← PowerShell 위치
    practice/
      scene.xml                 ← 내가 만든 모델
      probe.py                  ← 정지한 상자의 접촉점 검사
      motion.py                 ← 손과 패드의 목표 위치
      contacts.py               ← 상자가 받는 힘 계산
      run.py                    ← 실험 실행과 CSV 기록
      force_lab.py              ← 측정한 법선력으로 패드 명령 갱신
    solution/                   ← 대조용 완성 파일
```

편집기에서 확장자까지 파일 이름을 입력한다. 탐색기의 ‘파일 확장명’을 켜 두면 scene.xml.txt 같은 실수를 확인하기 쉽다. 이번 실습에서는 매번 새 MjData를 생성하므로 직전 실험의 물체 자세가 다음 실험으로 넘어가지 않는다.

## 2장 · 테이블과 상자만으로 접촉을 찾는다

**① 작성**　practice/scene.xml에 아래 전체를 입력한다. box의 size는 반길이다. 질량은 0.12kg, 한 변은 0.06m다. 바닥에서 상자 밑면까지 처음에 몇 mm가 비어 있을지 계산한다.

```xml
<mujoco model="contact_bench">
  <option timestep="0.002" integrator="implicitfast"/>
  <default>
    <geom friction="0.8 0.005 0.0001"/>
  </default>
  <worldbody>
    <light pos="0 -0.4 0.7" dir="0 0.5 -1"/>
    <geom name="table" type="plane" size="0.4 0.24 0.01"
          rgba="0.35 0.42 0.45 1"/>
    <body name="block" pos="0 0 0.031">
      <freejoint name="block_free"/>
      <geom name="box" type="box" size="0.03 0.03 0.03"
            mass="0.12" rgba="0.95 0.42 0.12 1"/>
    </body>
  </worldbody>
</mujoco>
```
**② 작성**　practice/probe.py에 다음을 입력한다. mj_step을 250회 진행해 상자를 가라앉히고, mj_forward로 현재 자세의 접촉 목록을 갱신한다.

```python
from pathlib import Path

import mujoco

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
data = mujoco.MjData(model)
for _ in range(250):
    mujoco.mj_step(model, data)
mujoco.mj_forward(model, data)
print(f"time={data.time:.3f} s, z={data.body('block').xpos[2]:.5f} m")
for i in range(data.ncon):
    c = data.contact[i]
    print(model.geom(c.geom1).name, model.geom(c.geom2).name,
          f"distance={c.dist:.6f} m")
```

```powershell
..\.venv\Scripts\python.exe practice\probe.py
```

**판정**　초기 간격은 0.031 − 0.030 = 0.001m다. 기준 실행은 0.500초에 중심 높이 0.02994m와 table–box 네 줄을 출력했다. ncon은 접촉점 수다. 같은 두 물체가 여러 점에서 닿을 수 있다. dist의 작은 음수는 접촉 모델이 허용한 미세한 겹침이다. **손 실험**　시작 높이를 0.10으로, 반복 횟수를 1로 바꿔 공중에서 두 물체 이름이 출력되는지 확인한 뒤 두 값을 복구한다.

## 3장 · 손과 패드를 모델에 조립한다

**① 삽입**　scene.xml에서 상자 body를 닫은 뒤, 기존 `</worldbody>` 바로 위에 아래 블록을 넣는다. hand와 block은 같은 worldbody의 자식이다.

```xml
    <body name="hand" pos="-0.16 0 0.031" gravcomp="1">
      <joint name="rail" type="slide" axis="1 0 0" range="0 0.28"/>
      <joint name="lift" type="slide" axis="0 0 1" range="0 0.16"/>
      <geom type="box" pos="0 0 0.081" size="0.023 0.075 0.012"
            mass="0.30" contype="0" conaffinity="0" rgba="0.4 0.5 0.6 1"/>
      <body name="left" pos="0 0.062 0" gravcomp="1">
        <joint name="jaw_l" type="slide" axis="0 -1 0" range="0 0.042"/>
        <geom type="capsule" fromto="0 0 0.024 0 0 0.080" size="0.004"
              mass="0" contype="0" conaffinity="0"/>
        <geom name="pad_l" priority="1" type="box" size="0.022 0.009 0.025"
              mass="0.05" rgba="0.12 0.72 0.7 1"/>
      </body>
      <body name="right" pos="0 -0.062 0" gravcomp="1">
        <joint name="jaw_r" type="slide" axis="0 1 0" range="0 0.042"/>
        <geom type="capsule" fromto="0 0 0.024 0 0 0.080" size="0.004"
              mass="0" contype="0" conaffinity="0"/>
        <geom name="pad_r" priority="1" type="box" size="0.022 0.009 0.025"
              mass="0.05" rgba="0.12 0.72 0.7 1"/>
      </body>
    </body>
```
**② 삽입**　같은 파일의 `</worldbody>`와 `</mujoco>` 사이에 다음을 넣는다.

```xml
  <actuator>
    <position name="x_ref" joint="rail" ctrlrange="0 0.28" kp="900" kv="35"/>
    <position name="z_ref" joint="lift" ctrlrange="0 0.16" kp="900" kv="35"/>
    <position name="l_ref" joint="jaw_l" ctrlrange="0 0.042" kp="300" kv="5"/>
    <position name="r_ref" joint="jaw_r" ctrlrange="0 0.042" kp="300" kv="5"/>
  </actuator>
```

```powershell
..\.venv\Scripts\python.exe -m mujoco.viewer --mjcf=practice\scene.xml
```

**손 실험**　Control에서 x_ref를 0.16 근처로 옮겨 손을 상자 위에 맞춘다. l_ref와 r_ref를 각각 약 0.038로 올린 뒤 z_ref를 천천히 올린다. 두 패드의 축 부호가 반대라서 같은 양의 명령으로 서로 가까워진다. 회색 손바닥과 연결봉은 충돌을 끄고, 청록색 pad_l과 pad_r가 접촉하도록 했다. 바닥과 섞이는 패드의 색과 이름을 구분해 본다.

## 4장 · 힘을 주기 전에 동작을 시간표로 쓴다

**작성**　practice/motion.py에 전체를 입력한다. 세 반환값은 손의 X 이동량, Z 이동량, 각 패드의 안쪽 이동량이다. 모두 m 단위이며 시작 자세에 대한 관절 변위다.

```python
def ramp(t, start, duration):
    return min(1.0, max(0.0, (t - start) / duration))


def command(t, mode):
    if mode == "push":
        jaw = 0.038 * ramp(t, 0.1, 0.4)
        x = 0.26 * ramp(t, 0.7, 1.5)
        return x, 0.0, jaw

    x = 0.16 * ramp(t, 0.3, 1.0)
    jaw = 0.038 * ramp(t, 1.5, 0.5)
    z = 0.12 * ramp(t, 2.3, 1.0)
    return x, z, jaw
```

| 단계 | 밀기 | 집기 |
|---|---|---|
| 접근 전 | 빈 공간에서 패드를 먼저 닫는다 | 패드를 연 채 상자 양옆으로 접근한다 |
| 접촉 | 닫은 패드의 앞면으로 상자를 민다 | 좌우 패드가 상자의 양 측면을 누른다 |
| 유지 | X 명령을 0.26m로 유지한다 | 2.3초부터 Z 명령을 0.12m까지 올린다 |

**계산**　집기에서 x_ref가 0.16이면 손의 월드 x는 −0.16 + 0.16 = 0이다. 처음 패드 안쪽 면의 y거리는 중심에서 0.062 − 0.009 = 0.053m다. 상자의 반폭은 0.030m이므로 패드가 약 0.023m 들어가면 접촉이 시작된다. 그 이후 위치 액추에이터는 남은 위치 오차로 누르는 힘을 만든다.

**한 줄 확인**　아래 명령으로 물리 엔진을 켜기 전에 집기 시간표의 한 점을 확인한다. 2.8초에는 Z 램프가 절반 진행되어야 한다.

```powershell
..\.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'practice'); from motion import command; print(command(2.8,'grasp'))"
```
**판정**　약 (0.16, 0.06, 0.038)이 나온다. 이 숫자는 목표 변위다. 실제 손 높이는 뒤에서 lift 관절의 qpos로 따로 읽는다.

## 5장 · 어느 물체가 어떤 힘을 받았는지 읽는다

**작성**　practice/contacts.py에 입력한다. 첫 독해에서는 box_id를 찾아가는 줄과 normal에 더하는 줄을 연결해 본다. 두 번째 독해에서는 패드의 힘을 월드 Z축으로 변환하는 세 줄을 본다.

```python
import mujoco
import numpy as np


def box_loads(model, data):
    box_id = model.geom("box").id
    normal = {"table": 0.0, "pad_l": 0.0, "pad_r": 0.0}
    pad_z = 0.0
    count = 0
    wrench = np.zeros(6)
    for i in range(data.ncon):
        contact = data.contact[i]
        if box_id not in (contact.geom1, contact.geom2):
            continue
        other = contact.geom2 if contact.geom1 == box_id else contact.geom1
        name = model.geom(other).name
        if name in normal:
            mujoco.mj_contactForce(model, data, i, wrench)
            normal[name] += wrench[0]
            if name in ("pad_l", "pad_r"):
                axes = contact.frame.reshape(3, 3)
                force_on_geom2 = axes.T @ wrench[:3]
                sign = 1 if contact.geom2 == box_id else -1
                pad_z += sign * force_on_geom2[2]
            count += 1
    return count, normal, pad_z
```

| 코드 | 관측 의미 |
|---|---|
| data.contact[i] | 현재 스텝에 검출된 접촉점 하나. geom1, geom2는 geom ID다. |
| mj_contactForce(..., wrench) | 해당 점의 접촉 좌표계에서 힘 3개와 토크 3개를 읽는다. 첫 번째 힘 성분은 법선 방향이다. |
| normal[name] += wrench[0] | 같은 상대 물체에 속하는 접촉점들의 압축력을 N 단위로 더한다. |
| axes.T @ wrench[:3] | 접촉 기저가 행으로 저장되므로 전치행렬을 곱해 힘을 월드 벡터로 표현한다. |
| sign과 pad_z | geom2가 받는 힘을 기준으로 상자가 geom1이면 부호를 뒤집는다. 두 패드가 상자에 가하는 월드 수직력을 합산한다. |

**예측**　정지한 상자의 무게는 0.12 × 9.81 ≈ 1.177N이다. 양옆에서 똑같이 세게 누르면 두 법선력의 크기는 모두 양수다. 그래도 바닥에서 들어 올리려면 패드가 상자에 가하는 힘의 **월드 Z 성분**이 필요하다. 탁자 위에서는 table_N, 공중에서 정지했을 때는 pad_z_N을 무게와 대조하자. [접촉 좌표계와 마찰 모델](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html#contact) · [mj_contactForce](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html#mj-contactforce)

## 6장 · 실험 실행기를 두 부분으로 작성한다

**작성 A**　practice/run.py를 만들고 다음 코드를 입력한다. scene.xml은 run.py와 같은 디렉터리에서 읽는다. grip은 패드의 미끄럼 마찰계수이며 XML에서 패드의 priority를 1로 지정해 box의 0보다 우선한다. 박스와 테이블 사이의 계수는 0.8이다.

```python
import argparse
import csv
import time
from contextlib import nullcontext
from pathlib import Path

import mujoco

from contacts import box_loads
from motion import command

ROOT = Path(__file__).resolve().parent


def run(mode, grip, view):
    model = mujoco.MjModel.from_xml_path(str(ROOT / "scene.xml"))
    for name in ("pad_l", "pad_r"):
        model.geom(name).friction[0] = grip
    data = mujoco.MjData(model)
    dt = model.opt.timestep
    folder = ROOT / "results"
    folder.mkdir(exist_ok=True)
    path = folder / f"{mode}-mu{grip:g}.csv"
    window = nullcontext()
    if view:
        import mujoco.viewer as viewer
        window = viewer.launch_passive(model, data)
```
**이어 쓰기 B**　같은 파일에 아래 코드를 붙인다. with 줄은 run 함수 안에 있어야 한다. 창을 생략한 실행도 같은 물리 루프를 사용한다.

```python
    with window as gui, path.open("w", newline="") as stream:
        rows = csv.writer(stream)
        rows.writerow(["t_s", "x_m", "z_m", "lift_m", "points",
                       "table_N", "left_N", "right_N", "pad_z_N"])
        if gui:
            gui.cam.lookat[:] = [0, 0, 0.075]
            gui.cam.distance = 0.58
            gui.cam.azimuth = 120
            gui.cam.elevation = -20
```
**확인**　actuator에 넣을 목표와 joint에서 읽을 실제 위치를 구분해 둔다. lift_m에는 실제 lift 관절 변위를, z_m에는 상자 중심의 월드 높이를 넣는다. 손이 올라가고 상자가 남았는지 이 두 열로 알 수 있다. 7장의 두 블록까지 붙인 뒤 실행한다.

## 7장 · 명령, 측정, 적분 순서를 고정한다

**이어 쓰기 C**　run.py의 같은 with 블록 안에 아래 반복문을 붙인다. dt는 0.002초, 모터 명령은 매 스텝 갱신된다.

```python
        for step in range(round(4.0 / dt)):
            if gui and not gui.is_running():
                break
            tick = time.monotonic()
            x, z, jaw = command(data.time, mode)
            for name, ref in zip(("x_ref", "z_ref", "l_ref", "r_ref"),
                                 (x, z, jaw, jaw)):
                data.actuator(name).ctrl[0] = ref
```
**이어 쓰기 D**　바로 다음 줄에 붙인다. if step 줄은 위의 for step 내부다. 마지막 if __name__ 줄부터 파일 왼쪽 끝에서 시작한다.

```python
            if step % 5 == 0:
                mujoco.mj_forward(model, data)
                points, normal, pad_z = box_loads(model, data)
                pos = data.body("block").xpos
                lift = data.joint("lift").qpos[0]
                rows.writerow([data.time, pos[0], pos[2], lift, points,
                               normal["table"], normal["pad_l"], normal["pad_r"], pad_z])
                if gui:
                    gui.sync()
            mujoco.mj_step(model, data)
            if gui:
                time.sleep(max(0, dt - (time.monotonic() - tick)))
    print(path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["push", "grasp"])
    parser.add_argument("--grip", type=float, default=0.8)
    parser.add_argument("--view", action="store_true")
    args = parser.parse_args()
    if args.grip < 0:
        parser.error("--grip must be nonnegative")
    run(args.mode, args.grip, args.view)
```
**판정**　5스텝마다 현재 자세와 새 입력에 대해 mj_forward로 힘을 계산하고 같은 시각의 위치와 함께 기록한 뒤 mj_step으로 전진한다. 기록 간격은 0.01초, 4초 실험은 400표본이다. 마지막 기록 시각은 3.99초다. --view로 실행한 창을 일찍 닫으면 그 시각까지만 기록된다. [시뮬레이션 루프](https://mujoco.readthedocs.io/en/3.3.7/programming/simulation.html)

## 8장 · 밀기와 집기를 실행하고 판정한다

**실험 A · 밀기**　손의 초기 위치와 상자 폭을 보고 어느 시각쯤 밀기 시작할지 적은 뒤 실행한다.

```powershell
..\.venv\Scripts\python.exe practice\run.py push --view
$r = Import-Csv .\practice\results\push-mu0.8.csv
$r.Count
$r[150]
$r[-1]
```

![밀기 시작 전과 밀기 도중 및 마지막 유지 구간](images/push.jpg)

**기준 측정**　400표본 중 인덱스 150은 1.50초다. 이때 상자 중심 x는 약 0.0223m, 마지막 x는 약 0.1520m다. 마지막 z는 약 0.02994m로 테이블 위 높이를 유지한다. 손이 0.26m 이동하는 동안 상자가 덜 움직이는 이유를 초기 빈 공간과 연결해 설명한다.

**실험 B · 집기**　이번에는 2.00초에 양 패드가 상자를 누르는지, 2.60초에 바닥이 아직 하중을 받는지 확인한다.

```powershell
..\.venv\Scripts\python.exe practice\run.py grasp --view
$r = Import-Csv .\practice\results\grasp-mu0.8.csv
$r[200], $r[260], $r[-1] | Format-Table t_s,z_m,table_N,left_N,right_N,pad_z_N
```

| 시각 | 상자 z | 바닥 법선력 | 두 패드의 수직력 합 | 해석 |
|---|---|---|---|---|
| 2.00s | 0.0299m | 1.1772N | 약 0N | 패드는 옆에서 누르고 바닥이 무게를 받는다. |
| 2.60s | 0.0591m | 0N | 약 1.1773N | 바닥 접촉이 사라지고 패드가 무게를 받는다. |
| 3.99s | 0.1426m | 0N | 약 1.1779N | 양 패드 법선력은 각각 약 4.35N, 4.37N이다. |

actuator 힘, 패드 법선력, 상자가 받는 수직력은 각각 다른 물리량이다. 여기에 기록한 힘은 접촉점에서 읽었다.

## 9장 · 손은 올라가는데 왜 상자가 남았을까?

집기 시간표와 질량은 그대로 두고 패드 마찰만 0.03으로 바꾼다. 같은 grip 값으로 재실행하면 해당 파일을 갱신한다. 계수가 다른 실험은 서로 다른 CSV에 저장된다.

```powershell
..\.venv\Scripts\python.exe practice\run.py grasp --grip 0.03 --view
$s = Import-Csv .\practice\results\grasp-mu0.03.csv
$s[200], $s[260], $s[-1] | Format-Table z_m,lift_m,table_N,left_N,right_N,pad_z_N
```

![마찰 변화에 따른 상자 중심 높이와 패드가 가한 수직력의 직접 측정값](images/forces.png)

**그래프 읽기**　세로 점선은 들어 올리기 시작한 2.3초다. 아래 그래프의 가로 점선은 상자의 무게다. 낮은 마찰에서도 2.0초에 양쪽이 각각 약 4.48N으로 누른다. 하지만 2.6초에 패드가 지지한 수직력은 약 0.263N이고 나머지 약 0.919N은 테이블이 지지한다. 마지막에 손은 약 0.120m 올라갔지만 상자 중심은 0.02994m다.

**검산**　옆면 접촉의 마찰 한계를 단순화하면 최대 수직 지지력은 대략 μ(N왼쪽 + N오른쪽)이다. 0.03 × (4.48 + 4.48) ≈ 0.269N이다. 이 값과 상자의 무게를 비교하면 왜 누르는 힘은 있는데 들리지 않는지 설명할 수 있다. 접촉점의 방향과 운동 상태가 바뀌면 이 근사도 달라진다.

## 10장 · 접촉력을 읽어서 손가락 명령을 바꾼다

앞선 실험에서는 두 패드에 0.038m를 명령하고 생긴 힘을 기록했다. 이번에는 방금 측정한 평균 법선력이 목표 2N보다 작으면 조금 더 닫고, 크면 조금 연다. 좌우의 평균을 내므로 2N은 패드 한쪽당 목표다.

**작성**　practice/force_lab.py에 아래 코드를 쓴다. 이전에 작성한 box_loads와 command를 재사용한다.

```python
from pathlib import Path

import mujoco
import numpy as np

from contacts import box_loads
from motion import command

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
data = mujoco.MjData(model)
dt = model.opt.timestep
target_N = 2.0
jaw = 0.0
for step in range(round(4.0 / dt)):
    mujoco.mj_forward(model, data)
    _, normal, pad_z = box_loads(model, data)
    x, z, _ = command(data.time, "grasp")
    measured = (normal["pad_l"] + normal["pad_r"]) / 2
    if data.time >= 1.5:
        speed = np.clip(0.04 * (target_N - measured), -0.06, 0.06)
        jaw = np.clip(jaw + speed * dt, 0.0, 0.042)
    for name, ref in zip(("x_ref", "z_ref", "l_ref", "r_ref"), (x, z, jaw, jaw)):
        data.actuator(name).ctrl[0] = ref
    if step in (750, 1100, 1950):
        height = data.body("block").xpos[2]
        print(f"{data.time:.2f}s jaw={jaw:.4f}m normal={measured:.3f}N "
              f"pad_z={pad_z:.3f}N box_z={height:.4f}m")
    mujoco.mj_step(model, data)
```

```powershell
..\.venv\Scripts\python.exe practice\force_lab.py
```

**코드에서 찾기**　measured는 직전 입력으로 현재 자세에서 계산한 힘이다. 0.04의 단위는 (m/s)/N이다. 힘 오차를 손가락 이동 속도로 바꾼 뒤 dt를 곱해 새 목표 위치를 만든다. 두 clip은 이동 속도와 관절 목표가 각각 범위를 벗어나지 않게 한다.

**판정**　기준 실행의 3.90초 측정은 normal=2.000N, pad_z=1.177N, box_z=0.1422m였다. 내 normal이 목표 근처인지, pad_z가 무게를 지지하는지, box_z가 초기 0.03m보다 높은지를 함께 본다. target_N만 0.2로 낮춰 다시 실행한다. 손가락이 목표 힘을 만들어도 상자를 드는 데 충분한지는 다른 문제다.

## 11장 · 독립 과제와 디버깅 노트

**과제 1 · 처음 닿은 시각 찾기**　밀기 CSV에서 left_N 또는 right_N이 처음 0.01N을 넘는 행을 찾는다. 그 행과 직전 행의 시간, x, points를 기록한다. 탁자 접촉까지 포함한 points만 보고 패드 접촉 시각을 판단했을 때 어떤 차이가 생기는가?

**과제 2 · 잡기 성공 범위 좁히기**　grasp에서 --grip 0.1, 0.2, 0.4를 각각 실행한다. 3.99초에 z_m > 0.12m이고 table_N < 0.01N이면 이번 과제의 성공으로 정한다. 성공과 실패를 가르는 구간을 찾고 중간값을 한 번 더 시험한다.

**과제 3 · 질량 바꾸기**　먼저 기준 CSV를 복사한 뒤 scene.xml에서 box의 mass만 0.24로 바꾼다. 탁자 위 정지 상태의 table_N과 성공적으로 들어 올렸을 때의 pad_z_N이 약 2.35N인지 확인한다. height가 낮게 남으면 pad_z_N과 table_N의 합으로 무게를 검산한다.

```powershell
Copy-Item .\practice\results\grasp-mu0.8.csv .\practice\results\baseline.csv
..\.venv\Scripts\python.exe practice\run.py grasp
```

| 증상 | 원인을 좁히는 순서 |
|---|---|
| python.exe를 찾지 못함 | Get-Location으로 현재 폴더를 확인하고 Test-Path ..\.venv\Scripts\python.exe를 실행한다. |
| 모델/모듈을 찾지 못함 | dir practice로 scene.xml, contacts.py, motion.py, run.py가 같은 폴더인지 확인한다. |
| XML 파싱 오류 | 손은 worldbody 안, actuator는 worldbody 뒤에 넣었는지 확인한다. 파일명 확장자도 확인한다. |
| 패드가 헛돌고 힘이 0 | probe.py로 테이블 접촉부터 검사하고, grasp의 x 종착점, 패드 축 부호, box와 pad 이름을 확인한다. |
| 공중에서 pad_z_N이 약 −1.18N | geom2에 대한 힘을 상자에 대한 힘으로 바꾸는 sign과 axes.T를 확인한다. |
| 내 코드와 모델 중 어느 쪽이 문제인지 모름 | 아래 완성 예제를 같은 인자로 실행해 CSV에서 처음 달라지는 시각을 찾는다. |

```powershell
..\.venv\Scripts\python.exe solution\run.py grasp --grip 0.8
git diff --no-index solution\scene.xml practice\scene.xml
```

**실험 노트 한 줄**　내가 바꾼 속성 ______ / 고정한 속성 ______ / 예상한 변화 ______ / 판정 시각과 두 측정값 ______ / 이 결과가 설명하는 접촉 상태 ______.

검증 환경은 Linux, Python 3.12, MuJoCo 3.3.7이다. 그림은 실습 모델의 렌더링과 실제 CSV에서 생성했다. Windows 네이티브 PowerShell과 GUI에서의 실기 확인은 남아 있다. [MJCF XML 속성](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html) · [MuJoCo Python API](https://mujoco.readthedocs.io/en/3.3.7/python.html)
