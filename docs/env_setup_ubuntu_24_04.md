# [환경 구성] Ubuntu 24.04 LTS PC (ROS 2 Jazzy / Isaac ROS 4.0)

x86_64 PC에서 Isaac ROS 4.0(`release-4.0`) 컨테이너에 이 저장소의 cuMotion 이미지를 만들어 들어가기까지 **해야 하는 것만** 순서대로
적었습니다. 이 문서를 끝내면 이미지와 컨테이너가 준비되고, `isaac-ros activate`로 들어갑니다.

- 확인한 환경 (2026-11-23): RTX 5070 Laptop GPU, 드라이버 595.99, Docker 29.1.3, NVIDIA Container Toolkit 1.20.2, `isaac-ros-cli` 1.0.2
- 22.04(Humble)는 👉 [env_setup_ubuntu_22_04.md](env_setup_ubuntu_22_04.md), Jetson은 👉 [env_setup_jetson.md](env_setup_jetson.md)
- 막히면 👉 이 문서 [11. 문제 해결](#11-문제-해결)

> [!IMPORTANT]
> Isaac ROS 4.0부터 `isaac_ros_common/scripts/run_dev.sh`가 없습니다. 컨테이너는 **Isaac ROS CLI**(`isaac-ros` 명령)가 만들고 켭니다.
> 예전 문서의 `isaac-ros()` 셸 함수를 `~/.bashrc`에 등록했다면 지우세요. 같은 이름이라 CLI를 가립니다(`type isaac-ros`가 `/usr/bin/isaac-ros`여야 함).

> [!IMPORTANT]
> 시작하기 전에 호스트에 ROS 2 Jazzy, RB-Y1 SDK, 드라이버 워크스페이스를 빌드해 둡니다(드라이버 저장소 README).
> 8장에서 이미지에 넣을 로봇 모델을 드라이버 워크스페이스에서 가져옵니다.

| 순서 | 할 일 | 어디서 |
|---|---|---|
| 1~4 | 드라이버, Docker, NVIDIA Container Toolkit | 호스트 (한 번) |
| 5 | Isaac ROS CLI 설치·초기화 | 호스트 (한 번) |
| 6 | 홈 폴더 준비와 `ISAAC_ROS_WS`, 다시 로그인 | 호스트 (한 번) |
| 7 | 저장소 클론 | 호스트 (한 번) |
| 8 | cuMotion 레이어 켜기와 모델 번들 | 호스트 (번들은 URDF가 바뀔 때마다) |
| 9 | 이미지 빌드와 첫 진입 | 호스트 → 컨테이너 |
| 10 | 컨테이너 쓰기, 처음부터 다시 하기 | |

---

## 1. 지원 버전

* **호스트 OS**: Ubuntu 24.04 LTS (x86_64)
* **Isaac ROS**: **4.0** (`release-4.0`, ROS 2 Jazzy). 컨테이너 안도 Ubuntu 24.04 + Jazzy, CUDA 13.0
* **NVIDIA 드라이버**: 580 이상 (Isaac ROS 4.0 요구)

---

## 2. NVIDIA 그래픽 드라이버

```bash
nvidia-smi                               # GPU 모델명과 드라이버 버전(580 이상)이 나오면 3장으로 넘어갑니다
```

나오지 않으면 우분투가 권장하는 드라이버를 설치합니다(버전을 직접 고르면 화면이 안 나오는 경우가 있습니다).

```bash
sudo apt update
sudo apt install -y linux-headers-$(uname -r) build-essential dkms
ubuntu-drivers devices                   # 권장(recommended) 드라이버 확인
sudo ubuntu-drivers install
sudo reboot
```

> [!NOTE]
> 설치 뒤 화면이 나오지 않으면 [developer_manual — 그래픽 드라이버 설치 뒤 화면이 안 나올 때](developer_manual.md#1-그래픽-드라이버-설치-뒤-화면이-안-나올-때).

---

## 3. Docker, Docker Buildx, git-lfs

Ubuntu 24.04는 apt로 바로 설치됩니다.

```bash
sudo apt update
sudo apt install -y docker.io docker-buildx git git-lfs
sudo usermod -aG docker $USER            # docker 그룹은 6장 끝에서 다시 로그인해야 적용됩니다
docker buildx version
```

---

## 4. NVIDIA Container Toolkit

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
  && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update
sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

---

## 5. Isaac ROS CLI 설치와 초기화

```bash
# Isaac ROS 4.0 apt 저장소
k="/usr/share/keyrings/nvidia-isaac-ros.gpg"
curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key | sudo gpg --dearmor | sudo tee -a $k > /dev/null
f="/etc/apt/sources.list.d/nvidia-isaac-ros.list"
sudo touch $f
s="deb [signed-by=$k] https://isaac.download.nvidia.com/isaac-ros/release-4.0 noble main"
grep -qxF "$s" $f || echo "$s" | sudo tee -a $f

# CLI (termcolor를 먼저 설치하라는 것이 NVIDIA 4.0 문서의 순서)
pip install termcolor --break-system-packages
sudo apt-get update && sudo apt-get install -y isaac-ros-cli
sudo isaac-ros init docker
```

---

## 6. 홈 폴더 준비와 `ISAAC_ROS_WS`

CLI는 컨테이너를 켤 때 홈의 `~/.gitconfig`, `~/.ssh`, `~/.aws`, `~/.cache`, `~/.config`, `~/.bash_history`를 컨테이너에 붙입니다
(`/etc/isaac-ros-cli/.isaac_ros_dev-dockerargs`). **없는 것은 Docker가 root 소유 폴더로 만들어 버려서**, `~/.gitconfig`가 폴더가 되면
호스트의 git이 `unable to access '~/.gitconfig': Is a directory`로 멈춥니다. 미리 만들어 둡니다:

```bash
touch ~/.gitconfig ~/.bash_history
mkdir -p ~/.ssh ~/.aws ~/.cache ~/.config
```

워크스페이스 경로를 지정합니다. **`${ISAAC_ROS_WS:-…}` 형태여야** 합니다. CLI는 호스트 `~/.bashrc`를 컨테이너에도 붙이는데,
그냥 `export ISAAC_ROS_WS="$HOME/…"`이면 컨테이너 안에서 CLI가 넘긴 `/workspaces/isaac_ros-dev`를 `/home/admin/…`(없는 경로)로 덮어씁니다.

```bash
echo 'export ISAAC_ROS_WS="${ISAAC_ROS_WS:-$HOME/isaac_ros_ws}"' >> ~/.bashrc
```

**여기서 로그아웃했다가 다시 로그인합니다.** 그래야 모든 새 터미널에 `docker` 그룹과 `ISAAC_ROS_WS`가 적용됩니다. 확인:

```bash
echo $ISAAC_ROS_WS                        # /home/<사용자>/isaac_ros_ws
docker run --rm --gpus all ubuntu:24.04 bash -lc 'echo "NVIDIA runtime OK"'
```

---

## 7. 저장소 클론

```bash
mkdir -p ~/isaac_ros_ws/src && cd ~/isaac_ros_ws/src
git clone https://github.com/JeonSangMin-sw2/rby1_isaac_ros.git      # 이미 받았으면 건너뜁니다
```

> [!NOTE]
> 24.04에서는 NVIDIA 저장소를 클론하지 않습니다. 컨테이너는 CLI가 자기 Dockerfile(`/etc/isaac-ros-cli/docker`)과 이 저장소 `docker/`로
> 만들고, cuMotion·AprilTag·영상 보정은 이미지에 apt로 들어갑니다. 22.04·Jetson 문서의 `isaac_ros_common` 클론(`run_dev.sh`용)은
> 3.x 전용입니다. 2026-11-23 확인은 `src/isaac_ros_common`이 남아 있던(빌드하지 않은) 상태에서 했고, 없는 상태로 처음부터 다시 해 보지는 않았습니다.
>
> 워크스페이스를 `~/isaac_ros_ws`가 아닌 곳에 두면 6장의 `ISAAC_ROS_WS`와 이 문서의 `~/isaac_ros_ws`를 그 경로로 바꿉니다.

---

## 8. cuMotion 레이어 켜기와 모델 번들

이 저장소의 `docker/Dockerfile.cumotion`을 NVIDIA 베이스(`noble + ros2_jazzy`) 뒤에 붙입니다. 베이스는 NGC에 미리 빌드된 이미지를 받아
쓰고(`docker/Dockerfile.noble`, `docker/Dockerfile.ros2_jazzy`가 CLI의 같은 이름 파일 대신 쓰임), 로컬에서는 cuMotion 레이어만 빌드합니다.

### 8.1. CLI 설정 두 개

```bash
cd ~/isaac_ros_ws/src/rby1_isaac_ros

# 이미지 키 cumotion 추가 (워크스페이스 설정)
mkdir -p $ISAAC_ROS_WS/.isaac-ros-cli
cp docker/isaac-ros-cli/config.yaml $ISAAC_ROS_WS/.isaac-ros-cli/config.yaml

# Dockerfile 검색 폴더에 이 저장소 docker/ 추가 (CLI 자신의 설정을 교체, 원본은 .orig로 보관)
sudo cp /etc/isaac-ros-cli/.isaac_ros_common-config /etc/isaac-ros-cli/.isaac_ros_common-config.orig
sudo cp docker/isaac-ros-cli/isaac_ros_common-config /etc/isaac-ros-cli/.isaac_ros_common-config
```

* `/etc/isaac-ros-cli/.isaac_ros_common-config`는 `isaac-ros-cli` 패키지의 설정 파일입니다. CLI 업데이트 때 덮어쓸지 물으면 **지금 파일 유지**.
* CLI는 `$ISAAC_ROS_WS/../scripts/.isaac_ros_common-config`(보통 `~/scripts/`)가 있으면 그것을 먼저 읽습니다. 그 자리에는 파일을 두지 않습니다.

### 8.2. 모델 번들과 `rby1_msgs` (호스트)

이미지에 넣을 로봇 모델(번들 7개)과 드라이버 메시지 정의를 만듭니다. `DRIVER_WS`에 빌드해 둔 드라이버 워크스페이스를 줍니다:

```bash
cd ~/isaac_ros_ws/src/rby1_isaac_ros
DRIVER_WS=$HOME/ros2_driver_ws ./docker/make_bundles.sh       # 드라이버 워크스페이스 경로에 맞게
```

* 첫 줄에 쓴 드라이버 워크스페이스와 SDK 모델 경로가 나오고, 끝에 `Staged. Rebuild the image to bake them in.`이 나오면 됩니다.
* URDF나 드라이버 메시지가 바뀌면 이 명령 → 9장 빌드를 다시 합니다.

---

## 9. 이미지 빌드와 첫 진입

```bash
isaac-ros activate --build-local
```

* NGC 베이스(수십 GB)를 받은 뒤 cuMotion 레이어를 빌드합니다. 처음에는 오래 걸립니다(받는 속도에 따라 수십 분).
* 끝나면 컨테이너 셸이 뜹니다: `admin@<hostname>:/workspaces/isaac_ros-dev$`
* 그 과정에서 나오는 아래 메시지는 정상입니다:

| 메시지 | 이유 |
|---|---|
| `failed to resolve reference "nvcr.io/nvidia/isaac/ros:noble-ros2_jazzy-cumotion_…": not found` | CLI가 완성 이미지를 먼저 NGC에서 찾아봄. cuMotion 이미지는 NGC에 없어서 로컬 빌드로 넘어감 |
| `cp: cannot create regular file '/home/admin/.bashrc': Read-only file system` (`.profile`, `chown`도) | CLI가 호스트 `~/.bashrc`·`~/.profile`을 읽기 전용으로 붙임 |
| `udev: unrecognized service` | NVIDIA 진입 스크립트 |

컨테이너 안에서 이 저장소의 패키지를 빌드하는 것은 👉 **[README 2장](../README.md#2--컨테이너에서-패키지-빌드)**.

---

## 10. 컨테이너 쓰기, 처음부터 다시 하기

### 10.1. 컨테이너 쓰기

```bash
isaac-ros activate                        # 켜기·들어가기. 터미널을 더 열 때도 같은 명령 (실행 중인 컨테이너에 admin으로 붙음)
exit                                      # 컨테이너 셸에서 나오기
docker stop isaac_ros_dev_container       # 컨테이너 끄기 (호스트)
```

* 이미지는 저장돼 있으므로 다음부터 `--build-local`은 이미지 레이어를 바꿀 때(`docker/` 파일, 번들)만 붙입니다.
* 컨테이너에는 **`admin`으로** 들어갑니다(프롬프트 `admin@…`).

### 10.2. 처음부터 다시 하기

8~9장을 처음부터 다시 해 보려면 이 PC에서 만든 것을 되돌립니다. 1~7장(드라이버, Docker, CLI, 홈 폴더, 클론)은 그대로 둡니다.

```bash
docker rm -f isaac_ros_dev_container                                                       # 컨테이너
rm -rf $ISAAC_ROS_WS/.isaac-ros-cli                                                         # 8.1 워크스페이스 설정
sudo cp /etc/isaac-ros-cli/.isaac_ros_common-config.orig /etc/isaac-ros-cli/.isaac_ros_common-config   # 8.1 CLI 설정 원본
```

* 이미지는 지우지 않아도 됩니다. 남겨 두면 다시 빌드할 때 받은 베이스와 앞 단계가 재사용됩니다. 정말 처음부터 받고 싶을 때만
  `docker images | grep isaac/ros`로 보고 지웁니다(베이스를 지우면 수십 GB를 다시 받음).
* 번들(`docker/bundles/`)은 `make_bundles.sh`가 모델마다 다시 씁니다.

---

## 11. 문제 해결

| 증상 | 원인 | 할 일 |
|---|---|---|
| `./scripts/run_dev.sh: No such file or directory` | 4.0에서 없어짐 | 9장 `isaac-ros activate --build-local` |
| `ISAAC_DIR or ISAAC_ROS_WS environment variable is not set` | 6장 전에 연 터미널 | `source ~/.bashrc` 또는 새 터미널 |
| `Unable to run docker commands … log out and log back in` | `docker` 그룹이 아직 적용 안 됨 | 다시 로그인 (급하면 `newgrp docker` 후 `source ~/.bashrc`) |
| `Could not resolve all Dockerfiles` … `Docker search dirs: ['/etc/isaac-ros-cli/docker']` | 8.1의 `/etc` 설정 교체가 안 됨, 또는 `~/scripts/.isaac_ros_common-config`가 먼저 읽힘 | 8.1을 다시, `~/scripts/`의 그 파일 지우기 |
| `Dockerfile.noble`의 pip 단계에서 `Cannot uninstall packaging 24.0, RECORD file not found` | CLI가 NVIDIA 베이스를 처음부터 빌드하려 함 = 이 저장소 `docker/Dockerfile.noble`이 안 쓰임 | 위 줄과 같음 (검색 폴더) |
| 호스트 git이 `unable to access '…/.gitconfig': Is a directory` | 6장의 `touch ~/.gitconfig` 전에 컨테이너를 켬 → Docker가 root 폴더로 만듦 | `sudo rmdir ~/.gitconfig ~/.aws` (비어 있을 때) 후 6장의 `touch`·`mkdir` |
| 컨테이너에서 `echo $ISAAC_ROS_WS`가 `/home/admin/isaac_ros_ws` | 호스트 `~/.bashrc`가 `${ISAAC_ROS_WS:-…}` 형태가 아님 | 6장 형태로 고치고 컨테이너 다시 들어가기 |

이미지 레이어가 어떻게 이어지는지(왜 `Dockerfile.noble`을 이 저장소에 두는지, NGC 태그 해시 관리)는
👉 [developer_manual — 3. 이미지](developer_manual.md#3-이미지)의 Humble/Jazzy 표 아래.

---

## 12. 다음 단계

- 👉 **[README 2장](../README.md#2--컨테이너에서-패키지-빌드)** — 컨테이너 안에서 이 저장소의 패키지 빌드
- 👉 **[RBY1 cuMotion 가이드](tutorial_cumotion.md)** — 켜기, 예제, 설정
