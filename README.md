# 机械臂程序说明

机械臂完整功能代码

## 仓库说明

### 仓库目录

```
.
├── arm_demo3_config                            // 通过MoveIt！Setup Assistant 生成的机械臂参数文件
├── arm_ethercat                
│   ├── arm_ethercat.h                          // ethercat控制头文件，包含机械臂pdo信息
│   └── arm_ethercat.c                          // 包含主通讯线程
├── robot_arm_control                           
│   ├── include               	                
│   │   └── robot_arm_hw_interface.h			//ros_control接口类
│   └── src                                     
│       ├── robot_arm_ros_control.cpp			//控制节点主函数
│       └── robot_arm_hw_interface.cpp			//机械臂关节的声明，机械臂数据的收发处理
├── read_pcd                  	                
│   └── read_pcd.cpp                	        // 点云轨迹规划
├── image_process                  	            
│   └── image_process.cpp                	    // 订阅深度图像，发布点云
├── arm_group                  	            
│   └── robot_arm_planning.cpp                	// 笛卡尔轨迹规划
├── ros_astra_camera                            // 相机节点
└── README.md                                   // 项目说明文件
```

### 运行环境

| 操作系统     | 依赖库                                                                                                                                                                                                                    | 硬件                                           | Tool                        |
| ------------ |------------------------------------------------------------------------------------------------------------------------------------------------------|----------------------------------| ---------------------- |
| Ubuntu 18.04 | ros-melodic-moveit<br />PCL 1.9<br />Opencv 4.x<br />astra_camera相机驱动<br />Xenomai 3.2.1 <br />IGH 1.5.2      | IntelNUC <br />astra相机    | g++/clang++<br />CMake |
### Xenomai环境安装
#### 安装工具
```shell
sudo apt update
sudo apt-get install gcc git libncurses5-dev make flex bison libssl-dev libelf-dev automake
```
#### gcc版本切换
```shell
sudo apt install gcc-7 g++-7

sudo update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-7 70

sudo update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-9 90

sudo update-alternatives --config gcc
```
#### xenomai官方Linux5.10.76源码
*Xenomai官方做好的内核源码链接如下，源码包名字如 linux-dovetail-v5.10.76-dovetail3.tar.gz*
```shell
https://source.denx.de/Xenomai/linux-dovetail/-/tree/v5.10.76-dovetail3
```
#### xenomai源码
*最新的Xenomai的源码链接如下，源码包名字如“xenomai-v3.2.1.tar.gz”*
```shell
https://source.denx.de/Xenomai/xenomai/-/tree/v3.2.1
```
#### 解压压缩包
```shell
sudo tar xf linux-dovetail-v5.10.76-dovetail3.tar.gz
sudo tar xf xenomai-v3.2.1.tar.gz
sudo mkdir ~/xenomai
sudo cp -r linux-dovetail-v5.10.76-dovetail3 ~/xenomai
sudo cp -r xenomai-v3.2.1 ~/xenomai
```
#### 导入内核
```shell
cd ~/xenomai/linux-dovetail-v5.10.76-dovetail3
sudo ~/xenomai/xenomai-v3.2.1/scripts/prepare-kernel.sh --arch=x86_64
```
#### 配置内核
```shell
sudo make menuconfig
* General setup
​ 	--> Local version - append to kernel release: -xenomai（起个区分内核的名字）
        --> Timers subsystem
​ 		---> High Resolution Timer Support [*]（默认）
 
​* Pocessor type and features
	​ --> Processor family
		​ ---> Core 2/newer Xeon (if “cat /proc/cpuinfo | grep family” 
                                returns 6, otherwise set as Generic otherwise)
     --> Multi-core scheduler support []（关闭）
 
 
* Xenomai/cobalt
	​ --> Sizes and static limits
		​ ---> Number of registry slots  (512 --> 4096)
		​ ---> Size of system heap (Kb)  (4096 --> 4096)
		​ ---> Size of private heap (Kb) (256 --> 256)
		​ ---> Size of shared heap (Kb)  (256 --> 256)
		​ ---> Maximum number of POSIX timers per process (256 --> 512)
	​ --> Drivers
		​ ---> RTnet
			​ ---> RTnet, TCP/IP socket interface (Enable)
				​ ----> Drivers
					​ -----> New intel(R) PRO/1000 PCIe(Gigabit) [M]（模块）
					​ -----> Realtek 8169(Gigabit) [M]（模块）
					​ -----> Loopback [M]（默认）
				​ ----> Add-Ons
					​ -----> Real-Time Capturing Support [M]（模块）
	
* Power management and ACPI options
	​ --> CPU Frequency scaling
	​ 	---> CPU Frequency scaling []（关闭）
	​ --> ACPI (Advanced Configuration and Power Interface) Support
	​ 	---> Processor []（关闭）
	​ --> CPU Idle
		​ ---> CPU idle PM support []（关闭）
 
* Memory Management Options
	​ ---> Transparent Hugepage Support []（关闭）
	​ ---> Allow for memory compaction []（关闭）
	​ ---> Contiguous Memory Allocation []（关闭）
	 ---> Page Migration []（关闭）
 
​* Device Drivers
      --> Unisys visorbus driver [](关闭) 
		​ 
```
#### 编译内核映像、模组
```shell
sudo make -j4 bzImage
sudo make modules
sudo make INSTALL_MOD_STRIP=1 modules_install
```
#### make modules时可能会报如下错误（多数安装中都有遇到）：
*canonical-certs.pem*
```shell
make[1]: *** No rule to make target 'debian/canonical-certs.pem', needed by 'certs/x509_certificate_list'.  Stop.
make: *** [Makefile:1868: certs] Error 2

命令行中执行

sudo scripts/config --disable SYSTEM_TRUSTED_KEYS
```
*canonical-revoked-certs.pem*
```shell
make[1]: *** No rule to make target 'debian/canonical-revoked-certs.pem', needed by 'certs/x509_revocation_list'.  Stop.
make: *** [Makefile:1868: certs] Error 2

命令行中执行

sudo scripts/config --disable SYSTEM_REVOCATION_KEYS
```

*BTF: .tmp_vmlinux.btf: pahole (pahole) is not available*
```shell
Failed to generate BTF for vmlinux

Try to disable CONFIG_DEBUG_INFO_BTF

make: *** [Makefile:1113: vmlinux] Error 1

一般是系统缺少dwarves软件包导致。

sudo apt install dwarves
```
*"FAILED unresolved symbol udp_sock"*
```shell
FAILED unresolved symbol udp_sock
make: *** [Makefile:1179: vmlinux] Error 255

这个问题没有得到很好的解决，试过在18.04中编译，20.04下gcc7.5.0编译，都遇到同样问题。但是失能以下指令将不会报错，可能引起的问题尚不确定

sudo scripts/config --disable CONFIG_DEBUG_INFO_BTF 
```
*“loading initial ramdisk”（Can't allocate initrd）*
```shell
 这是一个在安装完新的内核重启后可能会遇到的问题。编译内核过程中，当安装内核模块时未使用“INSTALL_MOD_STRIP=1”标注，会导致initrd文件过大，Grub 2.04无法支持过大的initrd文件（如500M），可通过以下命令解决

sudo make INSTALL_MOD_STRIP=1 modules_install
```
#### 安装

```shell
将内核编译源码路径下的.config文件拷贝到/boot路径下，并重命名，其尾缀为第5步中“Local version”设置的内核名字：
sudo cp ~/xenomai/linux-dovetail-v5.10.76-dovetail3/.config /boot
sudo mv /boot/.config /boot/config-5.10.76-xenomai

将内核编译源码中的bzImage拷贝被到/boot下并重命名，尾缀同上：
sudo cp ~/xenomai/linux-dovetail-v5.10.76-dovetail3/arch/x86_64/boot/bzImage /boot
sudo mv /boot/bzImage /boot/vmlinuz-5.10.76-xenomai

将内核编译源码中的System.map拷贝被到/boot下并重命名，尾缀同上：
sudo cp ~/xenomai/linux-dovetail-v5.10.76-dovetail3/System.map /boot
sudo mv /boot/System.map /boot/System.map-5.10.76-xenomai

生成/boot/initrd.img-5.10.76-xenomai文件：
cd /lib/modules/5.10.76-xenomai
sudo update-initramfs -c -k 5.10.76-xenomai
```
#### 允许非root用户
```shell
sudo addgroup xenomai --gid 1234
sudo addgroup root xenomai
sudo usermod -a -G xenomai $USER
```
#### 配置GRUB（可选）
```shell
sudo gedit  /etc/default/grub

具体配置如下

GRUB_DEFAULT="Advanced options for Ubuntu>Ubuntu, with Linux 5.10.76-xenomai"

GRUB_TIMEOUT=10

GRUB_CMDLINE_LINUX_DEFAULT="quiet splash xenomai.allowed_group=1234"

更新grub

sudo update-grub
sudo update-grub2

 重启电脑，看下版本号是否发生变化

uname -a
dmesg | grep -i xenomai
```
#### 安装库
```shell
前面下载好的xenomai源码包里面没有configure脚本和makefile，需要手动生成，在源码根目录下使用./scripts/bootstrap命令。然后使用以下命令进行配置：

cd ~/xenomai/xenomai-v3.2.1
sudo ./scripts/bootstrap
sudo ./configure --with-pic --with-core=cobalt --enable-smp --disable-tls --enable-dlopen-libs --disable-clock-monotonic-raw
sudo make -j4
sudo make install

配置中的参数解释：位置无关代码、使用cobalt微内核、对称多处理、线程本地存储、动态加载基于Xenomai的库、使用单调递增时间来计时。
```
*可能遇到的问题 "possibly undefined macro: AC_ENABLE_SHARED"*
```shell
解决方法
sudo apt install automake libtool m4 autoconf 
```
*可能遇到的问题 configure: error: cannot find install-sh, install.sh, or shtool in "." "./.." "./../.."*
```shell
解决方法
sudo autoreconf -vif
```
#### 更新环境变量
```shell
echo '
### Xenomai
export XENOMAI_ROOT_DIR=/usr/xenomai
export XENOMAI_PATH=/usr/xenomai
export PATH=$PATH:$XENOMAI_PATH/bin:$XENOMAI_PATH/sbin
export PKG_CONFIG_PATH=$PKG_CONFIG_PATH:$XENOMAI_PATH/lib/pkgconfig
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$XENOMAI_PATH/lib
export OROCOS_TARGET=xenomai
' >> ~/.xenomai_rc

echo 'source ~/.xenomai_rc' >> ~/.bashrc
source ~/.bashrc

追加权限：

sudo chmod -R 777 /dev/rtdm/memdev-private
sudo chmod -R 777 /dev/rtdm/memdev-shared
```
#### 修复xenomai负延迟
```shell
sudo -s
echo 0>/proc/xenomai/latency
sudo /usr/xenomai/bin/latency

运行一段时间后记录下“last_best”的值，令YOUR_VALUE=这个值*1000

echo YOUR_VALUE>/proc/xenomai/latency 
```
### 编译IgH
#### 下载源码包
```shell
安装所需工具

sudo apt install autoconf autogen libtool
```
*下载IgH源码，源码包名字如“ethercat-e1000e-5.10.tar.gz”*
```shell
https://gitlab.com/etherlab.org/ethercat/-/tree/e1000e-5.10

cd ~/Download
sudo tar xf ethercat-e1000e-5.10.tar.gz
sudo cp -r ethercat-e1000e-5.10 ~/xenomai
cd ~/xenomai/ethercat-e1000e-5.10
```
#### 编译
```shell
sudo ./bootstrap
sudo ./configure --with-module-dir=/lib/modules/5.10.76-xenomai --enable-generic --enable-8139too=no --enable-e1000e --enable-cycles --enable-hrtimer --with-xenomai-dir=/usr/xenomai --prefix=/opt/etherlab
sudo make  #编译
sudo make modules  #编译模块
sudo make install  #安装
sudo make modules_install  #安装模块
```
#### 配置
```shell
sudo mkdir /etc/sysconfig  #创建文件夹
sudo cp /opt/etherlab/etc/sysconfig/ethercat /etc/sysconfig/  #复制配置文件
sudo cp /opt/etherlab/etc/init.d/ethercat /etc/init.d/  #复制启动脚本
sudo chmod a+x /etc/init.d/ethercat
sudo update-rc.d ethercat defaults

使能ethercat工具

sudo ln -s /opt/etherlab/bin/ethercat /usr/local/bin/ethercat
配置用户权限

sudo gedit /etc/udev/rules.d/99-EtherCAT.rules
输入下列内容  KERNEL=="EtherCAT[0-9]*", MODE="0664", GROUP="users" 

sudo cp devices/ec_generic.ko /lib/modules/$(uname -r)
sudo cp master/ec_master.ko /lib/modules/$(uname -r)

然后执行命令
sudo depmod

查看网卡MAC地址和类型
ifconfig

配置网卡
sudo gedit /etc/sysconfig/ethercat

在27行和56行处填入自己的网卡信息
MASTER0_DEVICE=" "
DEVICE_MODULES=" "
```
#### 启动主站
```shell
sudo /etc/init.d/ethercat start
如果主站启动则表示安装成功。

还有很多好用的ethercat tool，通过下面命令查看帮助
sudo ethercat --h
```
#### 配置系统
```shell
ethercat master可以跑了，接下来就是配置系统，让应用程序可以使用 /opt/etherlab/lib 到你的 /etc/ld.so.conf（/opt/ethercatlab前缀实在前面配置ethercat是选定的，默认是/opt/ethercatlab）

sudo gedit /etc/ld.so.conf
添加  /opt/etherlab/lib

sudo ldconfig
通过下面指令测试是否安装

sudo ldconfig -v | grep libether*
成功安装会显示  libethercat.so.1 -> libethercat.so.1.1.0
```
### 安装ROS
```shell
鱼香ros一键安装
wget http://fishros.com/install -O fishros && . fishros
```
### 安装Moveit!
```shell
20.04一键安装Moveit!
wget -O $HOME/moveit1_install.sh https://raw.githubusercontent.com/hermanye996/ros-install-one-click/main/moveit1_install.sh && sudo chmod +x $HOME/moveit1_install.sh && sudo bash $HOME/moveit1_install.sh && rm $HOME/moveit1_install.sh

```
### 运行方式

#### 编译

```shell
catkin_make 
source ./devel/setup.bash
```

编译完成后根据需要执行测试程序或主程序。

#### 运行

在arm_ws下打开终端

*ros_control节点*
```shell
source ./devel/setup.bash
roslaunch robot_arm_control robot_arm_control.launch
```

*控制机械臂*
```shell
source ./devel/setup.bash
roslaunch robot_arm_control robot_arm_moveit_group.launch
```

*相机node*
```shell
source ./devel/setup.bash
roslaunch astra_camera gemini.launch
```

*图像处理node*
```shell
source ./devel/setup.bash
rosrun image_process image_process
```

*点云处理node*
```shell
source ./devel/setup.bash
roslaunch read_pcd read_pcd.launch
```
*笛卡尔轨迹规划node*
```shell
source ./devel/setup.bash
rosrun arm_group robot_arm_goup
```
*总启动节点*
```shell
source ./devel/setup.bash
roslaunch read_pcd arm_bring.launch
```