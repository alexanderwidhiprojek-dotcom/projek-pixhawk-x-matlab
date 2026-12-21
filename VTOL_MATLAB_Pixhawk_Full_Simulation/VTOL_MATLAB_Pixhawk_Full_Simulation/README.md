# VTOL MATLAB × Pixhawk — Paket Simulasi 6-DOF Lengkap (MATLAB 3D Arena + Simulink SIL + MAVLink 6-DOF SITL)

## Tiga Jalur Simulasi di Dalam Paket Ini

1. **Simulasi 3D Arena KRTI VTOL di MATLAB (`03_MATLAB_3D_Arena_Simulator/sim_vtol_3d_arena.m`)**
   - Dinamika 6-DOF benda tegar + lag motor/ESC orde-1 + model baterai 4S LiPo (*voltage sag*).
   - Arena lengkap: **Ruangan Indoor** (Non-GPS, Optical Flow + LiDAR), **Pick-Up Payload** ($+0.5\text{ kg}$), **Lorong** ($X=5\text{–}8\text{ m}$), **Transisi EKF Bumpless ke Outdoor GPS** (melawan bias *origin* $2.16\text{ m}$ & angin lateral $1.8\text{ N}$), **Jatuh Bebas Parabolik Payload** ke Dropzone, hingga **Landing**.
   - Dilengkapi **D-Term Low-Pass Filter ($25\text{ Hz}$)** pada *inner rate loop* yang menurunkan *PWM chatter* sebesar **11.8%**.

2. **Model Simulink SIL Terhubung Penuh (`04_Simulink_SIL_and_Target_Builders/build_vtol_closedloop_sil_slx.m`)**
   - Jalankan `build_vtol_closedloop_sil_slx(true)` di MATLAB R2025b -> otomatis membuat `VTOL_ClosedLoop_SIL.slx` lengkap dengan kode MATLAB Function asli (*Guidance*, *Cascaded Controller + D-LPF*, *Quad-X Allocator*, *Plant 6-DOF*, *Unit Delay* feedback) dan langsung menjalankan `sim()`.

3. **Simulator Fisika 6-DOF MAVLink v2 SITL (`05_MAVLink_6DOF_SITL_and_HAL/mock_vtol_6dof_sitl.py` + `run_sitl_live_bridge.m`)**
   - Simulator 6-DOF real-time 100 Hz berbasis protokol biner MAVLink v2 UDP untuk mengetes `PixhawkHAL.m` (ARM, GUIDED, TAKEOFF, Velocity NED, Servo Gripper, LAND, RC CH5 Override) tanpa hardware fisik sebelum pindah ke Pixhawk asli (2.4.8 / 4 / 6C / 6X / Cube).
