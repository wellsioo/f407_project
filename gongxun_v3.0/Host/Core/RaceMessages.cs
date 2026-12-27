using System.Collections.Generic;

namespace Gongxun.Host
{
    // 固件日志使用稳定的 ASCII 名称。各页面统一在此翻译，未知字段保留原文。
    internal static class RaceMessages
    {
        private static readonly Dictionary<string,string> Names = new Dictionary<string,string> {
            {"radar_pwm","未保持指定雷达脉宽，请检查插座、实测值和展开状态"},
            {"map_empty","带柱巡航未扫到柱子，请核对遮挡和雷达标定"},
            {"map_expired","地图准备已超过 90 秒，请重新核对起点并扫描"},
            {"host_lost","上位机连接超时，实车已中止，请确认停稳"},
            {"turn","原地转向"}, {"turn_space","沿途转身空间不足，请检查车体外廓、余量和工位坐标"},
            {"turn_failed","转向反向、停滞或超时，请检查轮向和 IMU"},
            {"pose_lost","坐标误差过大或没有收敛，请检查打滑、定位和起点朝向"},
            {"xy_invalid","惯性积分中断，检查 IMU 三种帧和振动"},
            {"xy_limit","惯性单段超过 7.5 秒"},
            {"xy_disagree","轮算与惯性差异过大或轮程越界，检查安装方向与打滑"},
            {"xy_rest","未能重新建立静止基准，检查 IMU 和车身振动"},
            {"host_not_ready","本轮未就绪或编号不符，请确认停稳并重新准备"},
            {"profile_invalid","当前档案校验失败"}, {"profile_unmeasured","请确认必测组并关闭纯底盘模式"},
            {"profile_erase","Flash 擦除失败，旧档仍保留"}, {"profile_write","Flash 写入失败，请检查供电和写保护"},
            {"profile_full","档案序号已到上限"}, {"axis_moving","两次位置读数不同，请确保三轴停稳"},
            {"reset","主控复位，本次未重新认标记"}, {"busy","控制器正忙"},
            {"check","启动检查"}, {"survey","扫描障碍"}, {"go_qr","前往扫码点"}, {"qr","扫码"},
            {"go_raw","前往转盘"}, {"raw","原料入车"}, {"go_process","前往加工区"},
            {"put_process","放入加工位"}, {"get_process","加工取回"}, {"go_store","前往暂存区"},
            {"base","暂存下层"}, {"stack","同色码垛"}, {"home","返回启停区"}, {"finish","流程完成"},
            {"read","检查轴"}, {"axis","机械臂定位"}, {"servo","舵机动作"}, {"map","等待雷达"},
            {"code","等任务码"}, {"drive","定距行驶"}, {"aim","视觉对准"}, {"slot","核对车槽"},
            {"verify","落位确认"}, {"show","刷新车载显示"}, {"no_route","有工位不可达"},
            {"vision_limit","纠偏超出范围"}, {"vision_timeout","目标超时或图像不稳定"},
            {"need_zero","请核对三轴参考点"}, {"not_folded","未到收车姿态"},
            {"wheel_feedback","车轮反馈丢失或停滞"}, {"wheel_not_stopped","未确认四轮停稳，请检查轮速和回包"},
            {"pi_lost","树莓派心跳丢失"}, {"imu_stale","姿态数据过期"}, {"canceled","已中止"},
            {"screen_port","屏幕接 U14 选 4，备选 U12 选 2，委托树莓派选 0"}, {"screen_tx","屏串口发送失败"},
            {"screen_uart","屏串口接收异常"}, {"screen_page","未收到第 0 页应答"},
            {"screen_protocol","请核对指令屏协议与文本控件"}, {"screen_frame","屏回包格式不符"},
            {"screen_timeout","屏未应答，检查接线、波特率和供电"}, {"screen_text","读回文字不一致"},
            {"port_or_args_or_busy","请核对屏口、测试码、计数和主控占用状态"},
            {"pi_camera","树莓派报告相机异常"}, {"pi_radar","树莓派报告地图采集失败"},
            {"pi_display","树莓派报告显示失败"}, {"pi_calibration","树莓派参数未就绪"},
            {"pi_error","树莓派返回异常"}, {"ports","通信端口初始化失败"},
            {"axis_config","请检查轴参数"}, {"arm_config","检查 X/Emm 模式、应答、细分、使能及静止状态"},
            {"axis_ack","机械轴未确认指令"}, {"axis_offline","机械轴通信超时"},
            {"axis_fault","机械轴反馈异常"}, {"axis_speed","机械轴速度或单段时长超限"},
            {"axis_stall","机械轴未按预期移动"},
            {"arm_collision","当前姿态超出防撞边界，请核对升降高度、回转和伸缩"},
            {"tray_depth","检查车槽目标和下降极限。0 按三个车槽中最浅的标定高度保护"},
            {"arm_clearance","工位下降前缺少安全间隙，请复核回转、伸缩和升降示教"},
            {"distance","停车里程超差"}, {"yaw","航向偏差过大"},
            {"cross_track","停车横向里程超差，请检查轮速、保向和打滑"},
            {"tray_fixed","固定车槽需要三个不同的平面点位"}, {"tray_duplicate","三个换槽脉宽必须不同"},
            {"process_duplicate","加工位重合"}, {"store_duplicate","下层点位重合"}, {"stack_duplicate","上层点位重合"},
            {"drive_feedback","底盘反馈异常"}, {"inventory","物料顺序或位置不符"},
            {"action_timeout","单步动作超时"}, {"dispatch","设备忙或指令无效"},
            {"wheel_sign","四个轮向只能填写 1 或 -1"}, {"axis_sign","升降与伸缩方向应为 1 或 -1"},
            {"ppr","每圈脉冲限 3200 或 6400"}, {"axis_speed_limit","请核对轴行程和限速"},
            {"wiring","舵机或屏幕接线与本车不符。请在参数与示教页点“恢复实车插座”，复核变更项。"},
            {"servo_range","检查插座号和脉宽范围"}, {"servo_port","两个舵机不能共用插座"},
            {"claw","核对夹爪开合值和脉宽范围"}, {"tray","核对三个换槽脉宽和范围"},
            {"scanner","核对雷达舵机脉宽和范围"}, {"clearance","安全高度应高于各点，检查伸长方向"},
            {"folded","收车姿态越过软限位"}, {"stack_height","码垛位置应高于对应的下层"},
            {"pose_range","示教点越过轴限位"}, {"grid_25mm","工位坐标应为 25 mm 的倍数"},
            {"qr_search_mm","扫码搜索间距应为 25 mm 的倍数"}, {"camera_matrix","回转和伸缩的视觉纠偏系数相关或为零"},
            {"brake_ramp","规划减速度不能大于底盘可用斜率"}, {"hash","参数校验值不一致"},
            {"busy_or_value","设备忙或参数不在有效范围内"}, {"check_config_or_busy","请检查参数同步、任务码和设备占用"},
            {"round_timeout","整轮超时"}, {"qr_timeout","无法识码"}, {"axis_range","超过轴限位"},
            {"blind","无视觉单件"}, {"commit","巡航打卡"},
            {"verify_skip","复核超时已放行"}, {"slot_skip","车槽免检放行"},
            {"aim_nominal","视觉超限，使用原示教点"}, {"aim_timeout","对准超时按当前点放行"},
            {"raw_blind","转盘超时盲抓放行"}, {"arrival_tol","里程超差已记残差继续"},
            {"screen_skip","刷屏异常已跳过"}, {"endgame_home","时限临近保底回家"}
        };

        public static string Text(string key)
        {
            string value;
            return Names.TryGetValue(key, out value) ? value : key;
        }
    }
}
