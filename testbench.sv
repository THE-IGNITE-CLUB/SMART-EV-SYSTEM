`timescale 1ns/1ps

module tb_ev_supervisory_top;
  reg        clk, rst;
  reg  [7:0] v1, v2, v3, v4, temp, soc;
  reg  [7:0] ref_speed, meas_speed;

  wire [3:0] bal_en;
  wire       contactor_on, fault_flag, derate_active;
  wire [7:0] duty_mon;
  wire       pwm_out;

  ev_supervisory_top dut (
    .clk           (clk),
    .rst           (rst),
    .v1            (v1), .v2(v2), .v3(v3), .v4(v4),
    .temp          (temp),
    .soc           (soc),
    .ref_speed     (ref_speed),
    .meas_speed    (meas_speed),
    .bal_en        (bal_en),
    .contactor_on  (contactor_on),
    .fault_flag    (fault_flag),
    .derate_active (derate_active),
    .duty_mon      (duty_mon),
    .pwm_out       (pwm_out)
  );

  // 100 MHz clock (10 ns period)
  always #5 clk = ~clk;

  initial begin
    $dumpfile("dump.vcd");
    $dumpvars(0, tb_ev_supervisory_top);

    // 1. Reset
    clk = 0; rst = 1;
    v1 = 8'd185; v2 = 8'd185; v3 = 8'd185; v4 = 8'd185; // 3.70 V
    temp = 8'd30; soc = 8'd80;                          // 30 deg C, 80% SoC
    ref_speed = 8'd180; meas_speed = 8'd80;
    #20;
    rst = 0;

    // 2. Normal operation -> derate_active = 0, duty_mon ramps to 255
    #500;

    // 3. Low SoC (15% <= 20%) -> Limp-Home Derating (derate_active = 1, duty_mon = 128)
    soc = 8'd15;
    #350;

    // 4. SoC recovers, Temp rises to 55 deg C (>= 50) -> stays derated at 128
    soc = 8'd80;
    temp = 8'd55;
    #350;

    // 5. Critical Over-Voltage fault on Cell 2 (>= 210) -> contactor opens, duty_mon = 0
    temp = 8'd30;
    v2 = 8'd215;
    #200;

    // 6. Voltage recovers -> fault stays latched, motor stays off
    v2 = 8'd185;
    #150;

    // 7. System reset -> recovers to normal driving
    rst = 1; #20;
    rst = 0; #300;

    $finish;
  end
endmodule