在 MATLAB 里把当前文件夹切到：

```matlab
cd('D:\Project_ALL\MATLAB_Simulink\shiliang')
```

然后先加载路径和参数：

```matlab
startup_coax_tiltrotor_project
p = init_coax_tiltrotor_params;
```

跑单元测试：

```matlab
run('tests/run_coax_tiltrotor_unit_tests.m')
```

跑一个不弹 GUI 的快速仿真：

```matlab
run_coax_tiltrotor_demo(false, 0.02)
```

想看 Simulink 图形界面的话：

```matlab
p.viewer.enable_realtime = true;
run_coax_tiltrotor_demo(true, 0.005)
```

或者直接打开模型：

```matlab
open_system('coax_tiltrotor_control_dynamics')
```

最推荐你第一次先跑：

```matlab
cd('D:\Project_ALL\MATLAB_Simulink\shiliang')
startup_coax_tiltrotor_project
run('tests/run_coax_tiltrotor_unit_tests.m')
run_coax_tiltrotor_demo(false, 0.02)
```

如果这两步都通过，再打开 `.slx` 看模块结构。


cd('D:\Project_ALL\MATLAB_Simulink\shiliang')
startup_coax_tiltrotor_project
data = run_coax_tiltrotor_stabilized_demo(false, 0.02);