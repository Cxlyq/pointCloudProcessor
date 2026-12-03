这是一套经过实机验证、支持开机自动恢复、适用于未来更换任意型号开发板（如 RK3588、树莓派、工控机）的标准部署手册。

硬件拓扑与网络规划说明
```text
[ 互联网/路由器 ]
       │ (Wi-Fi 或 外网上行网卡)
[ 台式主机 Host ] 静态 IP: 192.168.10.1 (充当网关与 NAT 路由)
       │ (RJ45 网线直连)
[ 板子 A 网口 1 ]
  板子 A (内部虚拟网桥 br0，充当双口千兆交换机) 静态 IP: 192.168.10.2
[ 板子 A 网口 2 ]
       │ (RJ45 网线直连)
[ 板子 B 网口 1 ] 静态 IP: 192.168.10.3 (网关指向主机 192.168.10.1)

  - 核心优势：三台设备同属二层同一局域网（192.168.10.0/24），ROS 2 发现机制无需特殊配置，完全零门槛通信；板子 A 和 B
    均能通过主机透明上网。
```

# 阶段一：台式主机配置（网关、NAT 共享、DDS 缓冲区）

在 **台式机（Ubuntu 22.04 / 24.04）** 上执行。

1. 查找网卡名称
```shell
# 查看连接板子 A 的网卡名（记为 <PC_LAN_IF>，例如 enx... 或 enp3s0）
ip link

# 查看主机真正访问互联网的网卡名（记为 <PC_WAN_IF>，例如 wlan0 或 enp4s0）
ip route | grep default
```

2. 配置连接板子 A 的静态 IP
```shell
# 创建/覆盖直连网络连接
sudo nmcli con add type ethernet con-name direct-lan ifname <PC_LAN_IF> \
    ipv4.addresses 192.168.10.1/24 \
    ipv4.method manual \
    ipv6.method disabled

sudo nmcli con up direct-lan
```


3. 开启并永久固化 NAT 互联网共享
```shell
# 1. 永久开启 Linux 内核 IP 转发
echo "net.ipv4.ip_forward=1" | sudo tee /etc/sysctl.d/99-ipforward.conf

# 2. 增大网络套接字缓冲区（防止 ROS2 大数据包/高频点云冲垮内核队列）
sudo tee -a /etc/sysctl.d/99-ros2-buffer.conf << 'EOF'
net.core.rmem_max=67108864
net.core.wmem_max=67108864
net.core.rmem_default=33554432
net.core.wmem_default=33554432
net.core.netdev_max_backlog=10000
EOF

sudo sysctl --system

# 3. 安装防火墙规则持久化工具
sudo apt update && sudo apt install -y iptables-persistent

# 4. 配置 NAT 转发规则（注意替换 <PC_WAN_IF>）
sudo iptables -t nat -A POSTROUTING -o <PC_WAN_IF> -j MASQUERADE
sudo iptables -A FORWARD -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
sudo iptables -A FORWARD -s 192.168.10.0/24 -j ACCEPT

# 5. 保存规则，确保开机自启
sudo netfilter-persistent save
```


# 阶段二：板子 A 配置（双网口虚拟网桥、Docker 防火墙放行）

在拥有双网口的板子 A 上执行。

1. 确认板子 A 的两个物理网口名

运行 ip link。在 RK3588 或其他板卡上，两个网口通常为：

  - 片上原生网口：通常名为 eth0（连接主机）
  - 外挂 PCIe 网口：通常名为 enP3p49s0 或 eth1（连接板子 B） (下文以 <IF_TO_PC> 和 <IF_TO_BOARD_B>
    代指)

2. 清理旧连接，建立硬件级虚拟网桥（br0）
```shell
# 1. 清理可能抢占网口的旧连接
sudo nmcli con delete "Wired connection 1" 2>/dev/null || true
sudo nmcli con delete direct-lan 2>/dev/null || true
sudo ip addr flush dev <IF_TO_PC>
sudo ip addr flush dev <IF_TO_BOARD_B>

# 2. 创建网桥 br0 并配置网络参数
sudo nmcli con add type bridge con-name br0 ifname br0
sudo nmcli con mod br0 ipv4.addresses 192.168.10.2/24 \
                       ipv4.gateway 192.168.10.1 \
                       ipv4.dns "223.5.5.5,114.114.114.114" \
                       ipv4.method manual \
                       ipv6.method disabled

# 3. 将两个物理网口挂载到网桥上（注意替换网口名）
sudo nmcli con add type bridge-slave con-name br-slave-pc ifname <IF_TO_PC> master br0
sudo nmcli con add type bridge-slave con-name br-slave-b ifname <IF_TO_BOARD_B> master br0

# 4. 激活网桥
sudo nmcli con up br0
sudo nmcli con up br-slave-pc
sudo nmcli con up br-slave-b
```

3. 固化网桥防火墙放行规则（核心：防 Docker 拦截跨网口转发）

Docker 默认会拦截经过 Linux 网桥转发的二层流量。通过以下配置彻底放行并持久化：
```shell
# 1. 写入内核参数：允许内核转发、禁止 iptables 过滤网桥内部通信、优化缓冲区
sudo tee /etc/sysctl.d/99-bridge-and-ros2.conf << 'EOF'
net.ipv4.ip_forward=1
net.bridge.bridge-nf-call-iptables=0
net.bridge.bridge-nf-call-ip6tables=0
net.bridge.bridge-nf-call-arptables=0
net.core.rmem_max=67108864
net.core.wmem_max=67108864
net.core.rmem_default=33554432
net.core.wmem_default=33554432
net.core.netdev_max_backlog=10000
EOF

sudo sysctl --system

# 2. 创建 systemd 服务：开机自动将 FORWARD 链置为 ACCEPT（覆盖 Docker 默认的 DROP）
sudo tee /etc/systemd/system/bridge-allow-forward.service << 'EOF'
[Unit]
Description=Ensure Bridge FORWARD is ACCEPT
After=docker.service network.target

[Service]
Type=oneshot
ExecStart=/sbin/iptables -P FORWARD ACCEPT
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now bridge-allow-forward.service
```

# 阶段三：板子 B 配置（客户端网络接入）

在作为下游终端的板子 B 上执行。

1. 确认连接网线对应的网口名

运行 ip link。确认插入板子 A 的网口名称（如 eth0 或 enP3p49s0，记为 <B_LAN_IF>）。

2. 配置静态 IP 并指向主机网关
```shell
# 清理旧的自动获取连接
sudo nmcli con delete "Wired connection 1" 2>/dev/null || true

# 配置静态 IP 192.168.10.3，默认网关直接指向主机 192.168.10.1
sudo nmcli con add type ethernet con-name direct-lan ifname <B_LAN_IF> \
                       ipv4.addresses 192.168.10.3/24 \
                       ipv4.gateway 192.168.10.1 \
                       ipv4.dns "223.5.5.5,114.114.114.114" \
                       ipv4.method manual \
                       ipv6.method disabled

sudo nmcli con up direct-lan

# 同步优化内核套接字缓冲区
sudo tee /etc/sysctl.d/99-ros2-buffer.conf << 'EOF'
net.core.rmem_max=67108864
net.core.wmem_max=67108864
net.core.rmem_default=33554432
net.core.wmem_default=33554432
net.core.netdev_max_backlog=10000
EOF
sudo sysctl --system
```


# 阶段四：网络与系统服务连通性验证

按照以下顺序验证，哪个步骤失败就检查对应机器：
```shell
# 1. 在板子 B 上验证内网互通
ping -c 2 192.168.10.2   # 板子 B -> 板子 A
ping -c 2 192.168.10.1   # 板子 B -> 主机 (穿透板子 A 网桥)

# 2. 在板子 B 上验证外网
ping -c 2 223.5.5.5       # 板子 B -> 互联网公网 IP
ping -c 2 baidu.com      # 板子 B -> 域名解析

# 3. 在主机上反向验证
ping -c 2 192.168.10.3   # 主机 -> 板子 B
```


# 阶段五：跨设备 ROS 2 运行标准规范

在三台设备上运行 ROS 2 或启动 Docker 容器时，必须遵循以下标准：

1. Docker 容器启动参数（板子 A/B 运行容器时必加）
```dockerfile
docker run -it \
  --net=host \
  --ipc=host \
  --privileged \
  <你的镜像名称> /bin/bash
```


必须开启 --net=host，否则容器内部网络与网桥隔离，无法接收跨主机的 DDS 组播。

2. ROS 2 环境变量统一

将以下两行加入到三台机器（及容器）的 ~/.bashrc 中：

export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0

3. 时钟精准对齐（跨机传输点云/网格计算单向延迟必备）

以主机为时钟基准源，在主机上安装 chrony 并开放同步：

  - 主机：在 /etc/chrony/chrony.conf 中追加 allow 192.168.10.0/24，执行 sudo systemctl
    restart chronyd。
  - 板子 A & B：在 /etc/chrony/chrony.conf 中配置 server 192.168.10.1 iburst，执行 sudo
    systemctl restart chronyd。
  - 运行 chronyc tracking 确认 Offset 处于微秒级别。

