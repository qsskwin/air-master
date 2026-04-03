
本文档旨在记录新飞控`雷迅7-Nano`+`Ardupilot`的使用方法
[官方文档](https://doc.cuav.net/controller/7-nano/zh-hans/)

[TOC]
## 总览
### 硬件连接
- 安装方向
  ![alt text](.assets/image-2.png)
- 接收机连接
  ![alt text](.assets/image.png)
- 电源连接
  ![alt text](.assets/image-1.png)
- GPS模块
  本模块集成了GPS、罗盘、安全开关、蜂鸣器、LED状态灯
  但官方文档中GPS模块的接线(10Pin口),但是实际配的线是4Pin口,猜测是接某个can口

#### 外接模块
- UART-MavLink-wifi数传模块
  [购买链接](https://item.taobao.com/item.htm?abbucket=8&id=543496380565&mi_id=00001SjtZtoWO2QrvEln3VzuqRpKXO8j7GmNFZZTaBnni4A&ns=1&skuId=4711657656614&spm=a21n57.1.hoverItem.7&utparam=%7B%22aplus_abtest%22%3A%227fec9a78917c5ea99c2fa4e50555343d%22%7D&xxc=taobaoSearch)
  雷迅的话接Telem1/2
  地面站->必要硬件->串口中将对应端口波特率设置为115200
  电脑连接对应wifi(CUAVMLink...,密码:cuavmlink),选择UDP连接,端口号14550
- 外置磁力计
  [购买链接](https://item.taobao.com/item.htm?id=905318559567&spm=a21m98.27004841&skuId=5766717649308)  [相关文档](https://doc.cuav.net/others/c-compass/zh-hans/users-manual.html)
  默认接入can1线即可(can1-A/B)
- 光流模块
  [购买链接](https://micoair.cn/docs/MTF01-guang-liu-ce-ju-yi-ti-chuan-gan-qi-yong-hu-shou-ce)

## 调试
使用地面站:[MissionPlanner](https://github.com/ArduPilot/MissionPlanner/releases/tag/MissionPlanner1.3.83)

确认下载好固件后,用usb连接好飞控,点击右上角的连接.
若连接成功,拨弄飞控,可看见各个参数实时变化
![alt text](.assets/image-3.png)

### 初始参数
连上飞控后,必要硬件->Initial Tune Parament
![](.assets/初始参数.png)
之后点击计算初始参数就会根据你的无人机配置自动计算相应的参数
![alt text](.assets/写入初始参数.png)
==注意==:这里写入参数后会有一个弹窗,提示我们第一次测试飞行后将部分参数修改
![](.assets/待修改参数.png)

- MOT_THST_Hover 悬停时所需的油门百分比

#### 测试飞行后修改参数
- 修改`ATC_THR_MIN_MAX`为 0.5
找到`MOT_THST_Hover`参数,记下其值
- 修改`PSC_ACCZ_P`为`MOT_THST_Hover`的值
- 修改`PSC_ACCZ_I`为`MOT_THST_Hover`的值的==两倍==

### 机架选择
选择`4旋翼`和`'x'型`
![alt text](image.png)

### IMU&指南针
#### IMU校准
点击校准加速度计后,按步骤放置IMU正确方位后点击确定进入下一步
![alt text](.assets/image-4.png)

**校准姿势步骤**
1. 水平 - LEVEL： 机头朝前，正常水平放置。
2. 左侧 - LEFT： 向无人机的左侧翻转90°。
3. 右侧 - RIGHT： 向无人机的右侧翻转90°。
4. 机头朝下 - NOSE DOWN：机头垂直向下。
5. 机尾朝下 - TAIL DOWN： 机尾垂直向下，机头朝天。
6. 倒置 - UPSIDE DOWN： 整个无人机底部朝天，顶部朝地，完全翻转。

#### 水平校准 
在IMU校准完成后(需重启飞控),进行水平较准


#### 指南针(磁力计)校准

**tips**:因为7-Nano和GPS模块使用can线连接,所以需要在地面站中设置一下. 在全部参数中搜索"GPS",找到"GPS1_TYPE",将其值改为9(CAN),写入参数后断电重启.
之后HUD(虚拟仪表盘)中的GPS会显示`未定位`,未改动之前会显示`无GPS`
但这个设置只是让飞控与**GPS**成功通信,若只使用模块内部的磁力计,此步骤可省略
![alt text](.assets/image-9.png)

飞控本身内置有板载磁力计,但干扰较大,所以一般优先选择外置磁力计(GPS模块内的或者其他外置磁力计).
GPS模块接飞控CAN1-A口,(默认can1就行,can2似乎需要额外设置)
可以通过上下箭头调整磁力计的优先级
![alt text](.assets/image-5.png)

**校准姿势**
分别将机体 底部-左侧-右侧-机头-机尾-机背 **朝下** ,**然后旋转360°,再反着旋转回来**

若进度条未满,则重复上述动作
有GPS定位时校准可能快一些, 当然无GPS也能校准
若进度条快满的时候回到0, 表明干扰比较大导致校准失败, 可更换一个更空旷的场地重新校准

校准成功后断电重启, 可直接`rebot`,或者`ctrl+F`唤出快捷栏重启

建议勾选`Automationlly learn offsets`,意思就是让GPS自适应不同地方的磁场,没有实践,可靠性尚未可知

### 遥控器
#### 校准
按照提示点击校准后将每个拨杆打到最大值, 然后将三段式拨杆拨到**中间值**, 二段式拨杆拨到**低位**, 油门拉到最低, 再点击完成

==注意==:遥控器的pitch拨杆需和地面站中的值**反向**, 若未反向, 则作如下配置:
#### pitch通道的反向设置

全部参数列表->RC2(在遥控器校准界面可以看到每个通道对应的RC编号)->将RC2_REVERSE配置为1(reverse)
![](.assets/pitch反向设置.png)
#### 配置切换飞行模式的拨杆
![](.assets/飞行模式拨杆.png)
==注意:== 配置好此通道后,相应通道的功能配置`RCx_OPTION`需配置为0!!(Nothing)

#### fusi遥控器混控

### 动力
#### 电调校准
未校准电调时,上电会发出持续的`嘀~,滴~...`声
**注意**:此步需禁用**硬件安全开关**(后面有步骤)
1.将遥控器打开,油门推到顶,再给整机上电
2.断开电源,然后再次上电,后将油门拉到最低
3.电调发出`嘀嘀嘀,滴~`的声音之后即校准成功;轻推油门可看见电机转动.


#### 旋向检查
电机编号和旋向
PWM信号线与飞控的PWM输出口按此编号连接
![](.assets/电机编号与旋向.png)

初始设置->可选硬件->电机测试
查看电机旋向是否与图示相同

**小bug**:在电调校准后,电机测试会有随机几个**电机无响应**,不影响正常飞行,旋向检查需在解锁时仔细检查!!!
#### 电机怠速设置
`MOT_SPIN_MIN`:飞行中的最小油门百分比
`MOT_SPIN_ARM`:解锁时怠速状态下的油门
需要注意的是`MOT_SPIN_MIN`的值要**略大于**`MOT_SPIN_ARM`
![](.assets/电机怠速配置.png)

若出现起转失败的情况,可适当减小`MOT_SPOOL_TIME`的参数(但不能小于0.2)和增大`MOT_SPIN_ARM`和`MOT_SPIN_MIN`的值

### 安全相关配置
#### 关闭硬件安全开关
硬件安全开关就是GPS模块上的`safety`按钮,长按解锁/上锁.但实际使用时较为麻烦,所以将其关闭
配置/调试->全部参数,搜索"BRD_SAFETY_DEFLT",将其值改为0,之后断电重启
![alt text](.assets/image-8.png)

#### 设置故障保护
- 低电压保护
  > LiPo电池单电芯满电4.2V, 低于3.6V时视为低电压状态, 3.6*电池芯数,即为要设置的低电压阈值
- 遥控信号丢失保护
  > 一般接收器在遥控器信号丢失后有三种模式:
  > 1.无任何输出
  > 2.输出一个较低油门值
  > 3.保持信号丢失前的输出

  若要使用此功能,需将接收器的模式设置为第一种, 以此把无人机的控制权完全交给飞控

设置电池电压低于设定值后进入`RTL`(自动返航与降落)模式,

#### 用遥控器解锁/上锁
默认情况下:
解锁:左摇杆**右下**打死
上锁:左摇杆**左下**打死

使用拨杆对无人机上锁/解锁
找到想要配置的拨杆对应通道`Rcx`,在全部参数列表里找到对应通道配置
![](.assets/拨杆控制解锁.png)
使用拨杆Arming/Disarming时需将**油门拉到最低**, 一般情况下使用默认拨杆.

#### 电机紧急停转设置
来到全部参数列表, 找到要配置的通道, 将其`RCx_OPTION`设置为`Motor Emergency Stop`(其值为31)
![](.assets/紧急停桨配置.png)

#### 电机未起转保护
防止在有电机未起转的情况下推油门导致侧翻
找到`TAKEOFF_RPM_MIN`设置为略小于怠速状态下的转速值(单位:round/min),这个值需实际测量


## 光流
型号:[微空MTF-01](https://item.taobao.com/item.htm?from=cart&id=692735724689&mi_id=0000HR17WhiMFjz7hrDi9elcndLb1bzDbQH98tNbijAFHrs&skuId=5522133784265&spm=a1z0d.6639537%2F202410.item.d692735724689.1b457484Zx3eaH&upStreamPrice=13800)

[官方文档](https://micoair.cn/docs/MTF01-guang-liu-ce-ju-yi-ti-chuan-gan-qi-yong-hu-shou-ce)

[参考视频](https://www.bilibili.com/video/BV1qi4y1z7E1/?spm_id_from=333.337.top_right_bar_window_history.content.click&vd_source=1896f6063da1d3dc5be2273474348771)

#### 注意事项

#### 配置光流
![](.assets/微空光流配置.png)

#### 关闭GPS
由于不需要使用GPS,直接关闭,以免影响后续操作
- GPS1_TYPE 0

需要重新打开的话

#### 配置串口
确认好飞控上的接口对应的是UART几
- SERIALx_BAUD  115(115200)
- SERIALx_OPTIONS  0()
- SERIALx_PROTOCOL  1(MavLink1)

#### 测距仪类型
- FLOW_TYPE  5(MavLink)
  此步之后需要写入参数,刷新新的参数列表

- RNGFND1_TYPE 10
写入后会出现新的参数列表,在新的参数列表中:
- RNGFND1_MAX_CM 800(测距范围8m)
- RNGFND1_MIN_CM 1
- RNGFND1_ORIENT 25

完成如上配置后可在HUD界面的`状态`一栏查看以下参数应该会动态变化
opt_m_x
opt_m_y
opt_qua
rangefinderl

- `opt_qua`反映了光流数据的质量

#### 切换数据源
确认固件版本为4.1.1以上且:
- AHRS_EKF_TYPE 3
- EK3_SRC_OPTION 0(关闭速度融合/自动数据源选择,意思就是只使用光流)

之后设置数据源
- EK3_SRC2_POSXY 0 无数据源
- EK3_SRC2_POSZ 2 高度z数据源设为测距仪()
- EK3_SRC2_VELXY 5 XY速度数据源设为光流
- EK3_SRC2_VELZ 0
- EK3_SRC2_YAW 1 数据源设置为compass

选择遥控器通道切换数据
- RCx_OPTION 90(EK3数据源切换)

#### 飞行
之后就可以测试飞行了. 在arming时切换EK3的数据源(disarming下不支持切换),之后使用定高模式起飞将无人机稳定在一定高度后将飞行模式切换至Lioter模式即可实现光流定点


**飞行测试确保无误后最好备份一下参数!!!**

----

[雷迅7-Nano飞控官方文档](https://doc.cuav.net/tutorial/copter/basic-tuning.html)

[7-Nano总览](https://doc.cuav.net/controller/7-nano/zh-hans/)

[视频教程](https://www.bilibili.com/video/BV1MhUKYoEnD?spm_id_from=333.788.recommend_more_video.-1&vd_source=1896f6063da1d3dc5be2273474348771)

[更详细的视频教程](https://www.bilibili.com/video/BV1EdamzAEKs/?spm_id_from=333.337.search-card.all.click&vd_source=1896f6063da1d3dc5be2273474348771)
