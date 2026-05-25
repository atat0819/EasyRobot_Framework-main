// 模块枚举映射 (由 YAML 自动生成)
export enum ModuleIndex {
  m3508_fl = 0,
  m3508_fr = 1,
  m3508_bl = 2,
  m3508_br = 3,
  gm6020_yaw = 4,
  gm6020_pitch = 5,
  hi12_imu = 6,
  dt7_remote = 7,
  referee_system = 8,
  chassis_controller = 9,
  gimbal_controller = 10
}

export interface TelemetryData {
  meta: {
    uptime: number;
    cpu: number;
    heap: number;
  };
  bus: {
    can1_rx: number; can1_tx: number;
    can2_rx: number; can2_tx: number;
  };
  modules: Array<{
    name: string; // 映射自 ModuleIndex
    state: 'UNINIT' | 'RUNNING' | 'ERROR';
    errorCode: string; // Hex format
    costTimeUs: number;
  }>;
  waveforms: {
    chassis: {
      fl: { rpm: number; cmd: number };
      fr: { rpm: number; cmd: number };
      bl: { rpm: number; cmd: number };
      br: { rpm: number; cmd: number };
      power: number;
      powerLimit: number;
    };
    gimbal: {
      yaw: { angle: number; cmd: number };
      pitch: { angle: number; cmd: number };
      imu: { yaw: number; pitch: number };
    };
  };
  log?: string;
}