# Windows에서 배우는 MuJoCo

**실습 목표**　한 관절 로봇을 만들고, 센서로 움직임을 측정하고, 원하는 각도로 보내는 제어기를 조정한다. Windows 11 x64, PowerShell, Python 3.12와 MuJoCo 3.3.7을 기준으로 한다. 모든 장은 같은 폴더와 같은 모델을 사용한다.

![같은 모델의 시작 자세, 수직 자세, 목표 자세](images/arm.png)

주황색 막대는 움직이는 링크, 청록색 점은 끝점이다. 세 그림은 각도를 지정해 렌더링한 자세다. 목표 자세에 실제로 얼마나 가까워지는지는 마지막 실험에서 측정한다.

## 1장 · Windows에서 첫 모델 열기

64비트 Python 3.12와 Git for Windows를 설치한다. PowerShell을 열고 아래 명령을 한 줄씩 실행한다. 이미 레포를 받았다면 해당 레포 폴더에서 `git pull --ff-only`로 갱신하고 `cd windows-mujoco`부터 시작한다.

```powershell
git clone --branch master https://github.com/choichi5/Simulator_Study.git
cd Simulator_Study
py -3.12 -m venv .venv
cd windows-mujoco
..\.venv\Scripts\python.exe -m pip install mujoco==3.3.7
..\.venv\Scripts\python.exe -c "import mujoco; print(mujoco.__version__)"
..\.venv\Scripts\python.exe -m mujoco.viewer --mjcf=arm.xml
```

**성공 기준**　터미널에 3.3.7이 찍히고 창에 수직으로 매달린 막대가 보인다. 처음부터 정지해 있어도 정상이다. 오른쪽 Control을 열고 drive 슬라이더를 조금 움직여 보자. 힘을 되돌렸을 때 막대는 어느 쪽으로 움직이는가? 창을 닫으면 PowerShell로 돌아온다.

가상환경은 레포 폴더 Simulator_Study의 .venv에 만들고, 이후 명령은 모두 그 안의 windows-mujoco 폴더에서 실행한다. 명령의 ..은 상위 폴더를 뜻한다. 가상환경의 python.exe를 직접 지정하므로 활성화 명령은 생략한다. [Python 다운로드](https://www.python.org/downloads/windows/) · [Git for Windows](https://git-scm.com/downloads/win) · [MuJoCo 공식 Python 뷰어](https://mujoco.readthedocs.io/en/3.3.7/python.html#interactive-viewer)

## 2장 · 내 손으로 첫 관절 만들기

VS Code나 메모장에서 lab.py 옆에 **first.xml**을 만들고 아래 내용을 입력한다. 메모장에서는 파일 형식을 ‘모든 파일’로 골라 확장자가 .xml.txt가 되는 일을 피한다.

```xml
<mujoco model="first">
  <worldbody>
    <body name="link" pos="0 0 0.65">
      <joint name="shoulder" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.38" size="0.027"/>
    </body>
  </worldbody>
</mujoco>
```

```powershell
..\.venv\Scripts\python.exe -m mujoco.viewer --mjcf=first.xml
```

**좌표를 읽는 법**　body의 pos는 월드에서 관절이 달린 위치다. geom의 fromto는 그 몸체 안에서 캡슐 양 끝의 중심을 지정한다. 따라서 수직 자세에서 아래쪽 끝 중심의 높이는 0.65 − 0.38 = **0.27m**다. hinge는 Y축 주위의 회전 한 개만 허용한다.

**직접 수정**　끝 좌표 −0.38을 −0.50으로 바꾸고 저장한 뒤 뷰어를 다시 연다. 길이와 끝 높이를 예측한 다음 확인한다. 완성 예제 [arm.xml](arm.xml)을 열어 같은 body를 찾고, 추가된 floor 역할의 plane, 질량 mass, 각도 제한 range, 끝을 표시하는 site를 차례로 짚어 본다. 이후 실험은 arm.xml을 사용한다. [MJCF 속성 사전](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html)

## 3장 · Python으로 시간을 한 스텝씩 진행하기

lab.py 옆에 **first_step.py**를 만들고 아래 코드를 작성한다. 모델 파일은 구조와 상수를, data는 시간에 따라 달라지는 각도와 속도를 보관한다.

```python
import math
import mujoco

model = mujoco.MjModel.from_xml_path("arm.xml")
data = mujoco.MjData(model)
data.joint("shoulder").qpos[0] = math.radians(-45)
mujoco.mj_forward(model, data)
print("start", data.time, data.site("tip").xpos[2])
for _ in range(500):
    mujoco.mj_step(model, data)
mujoco.mj_forward(model, data)
print("end", data.time, data.site("tip").xpos[2])
```

```powershell
..\.venv\Scripts\python.exe first_step.py
```

**판정**　시작 높이는 약 0.3813m이고 끝 시간은 약 1초다. XML의 timestep이 0.002초이므로 500번 적분하면 1초가 된다. mj_forward는 시간을 전진시키지 않고 현재 자세의 끝점 좌표와 센서값을 갱신한다.

**손으로 풀기**　시작 각도를 0도로 바꾸면 중력의 회전 효과는 어떻게 될까? 실행 전 끝 높이를 예측하자. 수직 아래 방향에서는 질량중심과 축의 수평 거리가 0이므로 정지 상태가 유지되고 끝 높이는 약 0.27m다. [MuJoCo 시뮬레이션 루프](https://mujoco.readthedocs.io/en/3.3.7/programming/simulation.html)

## 4장 · 센서로 자유 진동 측정하기

```powershell
..\.venv\Scripts\python.exe lab.py passive --view
$rows = Import-Csv .\results\passive.csv
$rows.Count
$rows | Select-Object -First 1
$rows | Select-Object -Last 1
```

시작 각도는 −45도, 입력 토크는 0이다. 중력으로 흔들리고 관절의 damping 때문에 움직임이 줄어든다. 창을 끝까지 열어 두면 5초 동안 2,500개 표본이 기록된다. 화면 없이 수치만 얻을 때는 --view를 생략한다.

| CSV 열 | 단위 | 확인할 내용 |
|---|---|---|
| time_s | s | 적분 직전 시각. 첫 행은 0, 마지막은 4.998 |
| angle_deg | 도 | jointpos 센서의 라디안 값을 도로 변환한 값 |
| speed_rad_s | rad/s | jointvel 센서. 방향을 바꿀 때 부호도 바뀐다 |
| command_Nm | N·m | 다음 스텝에 인가할 명령. 이 모델의 모터 기어비는 1 |
| tip_z_m | m | 끝점의 월드 높이 |

**감쇠 실험**　arm.xml의 damping을 0.08에서 0.01로 낮춘다. 다시 실행하면 진동이 얼마나 오래 남는가? 같은 모드를 실행하면 CSV가 갱신되므로 먼저 아래 명령으로 기준 기록을 복사한다. 다음 장으로 가기 전에 0.08로 복구한다.

```powershell
Copy-Item .\results\passive.csv .\results\passive-baseline.csv
```

## 5장 · 일정한 힘으로 각도 바꾸기

```powershell
..\.venv\Scripts\python.exe lab.py torque --torque 0.4 --view
Import-Csv .\results\torque.csv | Select-Object -Last 1
```

lab.py에서 torque 분기를 찾는다. 이 모드에서는 관절이 어느 각도에 있든 같은 토크를 보낸다. 충분히 시간이 지나면 중력 토크와 모터 토크가 균형을 이룬다. 기본 모델에서 0.4N·m를 인가한 마지막 각도는 약 **32.44도**다.

**예측하고 확인**　균일한 링크의 질량중심은 축에서 약 0.19m 떨어져 있다. 중력 토크의 크기는 약 0.4 × 9.81 × 0.19 × sin(각도)다. 0.4N·m와 같게 놓으면 약 32.4도가 나온다. 토크를 −0.4로 바꾸면 어느 방향으로 정착할까? 결과의 부호를 확인한다.

**입력 제한**　--torque 3으로 실험하고 CSV의 command_Nm을 읽는다. 코드와 XML은 명령을 ±2로 제한한다. 강한 입력에서는 관절 제한도 운동에 영향을 준다. [공식 모터 속성](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html#actuator-motor)

## 6장 · PD 제어로 목표 추종하기

```powershell
..\.venv\Scripts\python.exe lab.py pd --target 30 --kp 8 --kd 0.6 --view
Import-Csv .\results\pd.csv | Select-Object -Last 1
```

제어기는 매 스텝 **명령 토크 = kp × (목표 각도 − 측정 각도) − kd × 측정 각속도**를 계산한다. 각도 계산에는 라디안을 쓴다. kp는 오차를 줄이는 방향으로 힘을 만들고 kd는 빠른 움직임에 제동을 건다. lab.py에서 센서를 읽는 줄, 제한을 적용하는 줄, mj_step 호출을 순서대로 따라가 보자.

![기준 모델에서 직접 측정한 세 입력의 시간별 관절 각도](images/response.png)

**왜 30도에서 조금 처질까?**　기본값의 마지막 각도는 약 27.53도다. 정지하면 속도 항은 0이 된다. 이때 중력을 버틸 토크를 만들려면 비례 항에 약 2.47도의 오차가 남아야 한다. 그림의 점선은 목표값이고 세 실선은 동일한 초기 상태에서 생성한 CSV다.

## 중급 과제 · 제어기를 튜닝하고 근거 남기기

목표는 30도다. ① 기본값 ② kp만 16으로 변경 ③ kp를 8로 복구하고 kd만 0.1로 변경하여 각각 실행한다. 매번 CSV를 pd-base.csv, pd-high-kp.csv, pd-low-kd.csv로 복사해 세 실험을 보존한다.

```powershell
..\.venv\Scripts\python.exe lab.py pd --kp 16 --kd 0.6
Copy-Item .\results\pd.csv .\results\pd-high-kp.csv
$r = Import-Csv .\results\pd-high-kp.csv
$angle = $r | ForEach-Object { [double]::Parse($_.angle_deg, [cultureinfo]::InvariantCulture) }
$angle | Measure-Object -Maximum
$angle[-1]
```

| 기록할 값 | 계산 방법 | 판단할 질문 |
|---|---|---|
| 최종 오차 | 30 − 마지막 각도 | 어느 설정이 중력에 덜 처지는가? |
| 오버슈트 | 최대 각도가 30을 넘은 양. 넘지 않으면 0 | 목표를 처음 지나칠 때 얼마나 더 가는가? |
| 포화 시간 | 절댓값 2인 명령의 행 수 × 0.002초 | 이득을 높여도 초기 토크가 같아지는 이유는? |

**풀이 방향**　kp를 높이면 같은 중력 토크를 만드는 데 필요한 오차가 작아진다. kd를 낮추면 감속 효과가 줄어 목표 부근의 진동이 커질 수 있다. 최종 각도와 최대 각도를 따로 비교해야 한다. 목표에 빨리 접근하면서 오버슈트도 작았던 설정 하나를 골라 두 측정값으로 설명하면 완성이다.

## 막혔을 때

| 증상 | 확인 및 해결 |
|---|---|
| py 또는 3.12를 찾지 못함 | Python 3.12 x64와 Python Launcher를 설치한 뒤 새 PowerShell에서 py -3.12 --version 확인 |
| arm.xml 또는 lab.py를 찾지 못함 | Get-Location과 dir로 현재 위치 확인. 두 파일이 보이는 windows-mujoco 폴더로 이동 |
| import mujoco 실패 | 1장의 가상환경 python.exe로 설치와 실행을 모두 수행 |
| 창이 뜨지 않음 | --view 없이 passive부터 실행해 CSV가 나오는지 확인. GUI만 실패하면 Windows 그래픽 드라이버와 로컬 데스크톱 세션 확인 |
| XML 오류 | 오류의 줄 번호에서 태그와 따옴표 확인. git diff -- arm.xml로 마지막 수정 비교 |
| 결과가 기준과 다름 | 0.002초, damping 0.08, 질량 0.4kg, 시작 −45도 확인. 창을 일찍 닫으면 행 수도 줄어든다 |

예제 전체 코드는 [arm.xml](arm.xml)과 [lab.py](lab.py)에 있다. 모델 로딩과 세 실험의 물리 수치는 MuJoCo 3.3.7로 실행 검증했다. 측정과 렌더링은 Linux에서 수행했으며 Windows 네이티브 창과 PowerShell 명령은 실기 검증하지 않았다.
