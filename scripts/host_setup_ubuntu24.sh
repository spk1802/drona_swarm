#!/usr/bin/env bash
set -e
step() { echo; echo "==================== $1"; }

. /etc/os-release
echo "Host: $PRETTY_NAME"

step "1/5  NVIDIA driver check"
if command -v nvidia-smi >/dev/null && nvidia-smi >/dev/null 2>&1; then
    DRV=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader | head -1)
    GPU=$(nvidia-smi --query-gpu=name --format=csv,noheader | head -1)
    echo "Found $GPU, driver $DRV"
    if [ "${DRV%%.*}" -lt 570 ]; then
        echo "WARNING: RTX 50-series (Blackwell) needs driver >= 570 (open kernel module)."
        echo "  Fix: sudo ubuntu-drivers install   (or: sudo apt install nvidia-driver-580-open), then reboot."
    fi
else
    echo "WARNING: nvidia-smi not working. Install the driver first: sudo ubuntu-drivers install ; reboot."
    echo "Continuing; Docker will still work, just without GPU (use the dev-cpu service)."
fi

step "2/5  Remove distro/snap Docker if present (conflicts with Docker's own packages)"
sudo snap remove docker 2>/dev/null || true
for p in docker.io docker-doc docker-compose docker-compose-v2 podman-docker containerd runc; do
    sudo apt-get remove -y "$p" 2>/dev/null || true
done

step "3/5  Docker Engine + Compose plugin (official apt repo)"
sudo apt-get update
sudo apt-get install -y ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu ${UBUNTU_CODENAME:-$VERSION_CODENAME} stable" \
    | sudo tee /etc/apt/sources.list.d/docker.list >/dev/null
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker "$USER"

step "4/5  NVIDIA Container Toolkit (lets containers use the GPU)"
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
    | sudo gpg --dearmor --yes -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list >/dev/null
sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker

step "5/5  X11 access for GUI windows from containers"
sudo apt-get install -y x11-xserver-utils
grep -q 'xhost +local:docker' ~/.profile 2>/dev/null || echo 'xhost +local:docker >/dev/null 2>&1' >> ~/.profile
xhost +local:docker >/dev/null 2>&1 || true

echo
echo "Done. LOG OUT AND BACK IN (or reboot) so the 'docker' group applies, then run:"
echo "  docker run --rm hello-world"
echo "  docker run --rm --gpus all ubuntu:22.04 nvidia-smi     # should print your RTX 5060"
