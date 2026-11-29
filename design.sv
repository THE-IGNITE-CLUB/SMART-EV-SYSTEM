// ============================================================
// 1. BMS Protection & Balancing Module
// ============================================================
module bms_controller (
  input  wire       clk,
  input  wire       rst,
  input  wire [7:0] v1, v2, v3, v4, // 20 mV/count (210=4.20V, 150=3.00V)
  input  wire [7:0] temp,           // Pack temperature in deg C
  output reg  [3:0] bal_en,         // Bleed switches [Cell4..Cell1]
  output reg        contactor_on,   // Main battery relay
  output reg        fault_flag,     // Critical fault indicator
  output reg  [1:0] state           // Observable FSM state
);

  localparam [7:0] OV_TH   = 8'd210; // 4.20 V Over-Voltage
  localparam [7:0] UV_TH   = 8'd150; // 3.00 V Under-Voltage
  localparam [7:0] BAL_ON  = 8'd200; // 4.00 V Start Balancing
  localparam [7:0] BAL_OFF = 8'd198; // 3.96 V Stop Balancing (Hysteresis)
  localparam [7:0] OT_TH   = 8'd60;  // 60 deg C Over-Temperature

  localparam [1:0] ST_NORMAL = 2'b00,
                   ST_BAL    = 2'b01,
                   ST_FAULT  = 2'b10;

  wire ov_fault  = (v1 >= OV_TH) || (v2 >= OV_TH) || (v3 >= OV_TH) || (v4 >= OV_TH);
  wire uv_fault  = (v1 <= UV_TH) || (v2 <= UV_TH) || (v3 <= UV_TH) || (v4 <= UV_TH);
  wire ot_fault  = (temp >= OT_TH);
  wire any_fault = ov_fault || uv_fault || ot_fault;
  wire need_bal  = (v1 > BAL_ON) || (v2 > BAL_ON) || (v3 > BAL_ON) || (v4 > BAL_ON);
  wire bal_done  = (v1 <= BAL_OFF) && (v2 <= BAL_OFF) && (v3 <= BAL_OFF) && (v4 <= BAL_OFF);

  always @(posedge clk or posedge rst) begin
    if (rst) begin
      state        <= ST_NORMAL;
      bal_en       <= 4'b0000;
      contactor_on <= 1'b0;
      fault_flag   <= 1'b0;
    end else begin
      case (state)
        ST_NORMAL: begin
          contactor_on <= 1'b1;
          fault_flag   <= 1'b0;
          bal_en       <= 4'b0000;
          if (any_fault)     state <= ST_FAULT;
          else if (need_bal) state <= ST_BAL;
        end

        ST_BAL: begin
          contactor_on <= 1'b1;
          fault_flag   <= 1'b0;
          bal_en[0]    <= (v1 > BAL_ON);
          bal_en[1]    <= (v2 > BAL_ON);
          bal_en[2]    <= (v3 > BAL_ON);
          bal_en[3]    <= (v4 > BAL_ON);
          if (any_fault)     state <= ST_FAULT;
          else if (bal_done) state <= ST_NORMAL;
        end

        ST_FAULT: begin
          contactor_on <= 1'b0;
          fault_flag   <= 1'b1;
          bal_en       <= 4'b0000;
          state        <= ST_FAULT;
        end

        default: begin
          contactor_on <= 1'b0;
          fault_flag   <= 1'b1;
          bal_en       <= 4'b0000;
          state        <= ST_FAULT;
        end
      endcase
    end
  end
endmodule

// ============================================================
// 2. Closed-Loop Motor PI + PWM Module
// ============================================================
module pwm_pi_controller (
  input  wire       clk,
  input  wire       rst,
  input  wire       enable,      // 1 = Run, 0 = Emergency stop
  input  wire [7:0] ref_speed,   // Target speed (0..255)
  input  wire [7:0] meas_speed,  // Measured motor speed (0..255)
  input  wire [7:0] max_duty,    // 255 normal, 128 derated (50%)
  output reg  [7:0] duty_cycle,  // Computed duty (0..255)
  output reg        pwm_out      // Gate drive to inverter/MOSFET
);

  reg signed [9:0]  error;
  reg signed [15:0] integral;
  reg signed [15:0] pi_next;
  reg        [7:0]  pwm_cnt;

  always @(posedge clk or posedge rst) begin
    if (rst) begin
      error      <= 10'sd0;
      integral   <= 16'sd0;
      duty_cycle <= 8'd0;
      pwm_cnt    <= 8'd0;
      pwm_out    <= 1'b0;
    end else begin
      pwm_cnt <= pwm_cnt + 8'd1;

      if (!enable) begin
        error      <= 10'sd0;
        integral   <= 16'sd0;
        duty_cycle <= 8'd0;
        pwm_out    <= 1'b0;
      end else begin
        error <= $signed({2'b00, ref_speed}) - $signed({2'b00, meas_speed});

        if ((integral + error) > 16'sd4095)
          integral <= 16'sd4095;
        else if ((integral + error) < 16'sd0)
          integral <= 16'sd0;
        else
          integral <= integral + error;

        pi_next = (error >>> 1) + (integral >>> 4);
        if (pi_next < 16'sd0)
          duty_cycle <= 8'd0;
        else if (pi_next > $signed({8'd0, max_duty}))
          duty_cycle <= max_duty;
        else
          duty_cycle <= pi_next[7:0];

        pwm_out <= (pwm_cnt < duty_cycle) ? 1'b1 : 1'b0;
      end
    end
  end
endmodule

// ============================================================
// 3. Chapter 9 Top-Level Supervisory Controller
// ============================================================
module ev_supervisory_top (
  input  wire       clk,
  input  wire       rst,
  input  wire [7:0] v1, v2, v3, v4,
  input  wire [7:0] temp,
  input  wire [7:0] soc,           // Pack State of Charge (0..100%)
  input  wire [7:0] ref_speed,
  input  wire [7:0] meas_speed,
  output wire [3:0] bal_en,
  output wire       contactor_on,
  output wire       fault_flag,
  output wire       derate_active,
  output wire [7:0] duty_mon,
  output wire       pwm_out
);

  wire [1:0] bms_state;
  wire       motor_en;
  wire [7:0] max_duty_limit;

  // 1. Instantiate BMS Protection & Balancing Module
  bms_controller u_bms (
    .clk          (clk),
    .rst          (rst),
    .v1           (v1),
    .v2           (v2),
    .v3           (v3),
    .v4           (v4),
    .temp         (temp),
    .bal_en       (bal_en),
    .contactor_on (contactor_on),
    .fault_flag   (fault_flag),
    .state        (bms_state)
  );

  // 2. Supervisory Glue Logic (Limp-Home Derating + Safety Interlock)
  assign derate_active  = (!fault_flag) && ((temp >= 8'd50) || (soc <= 8'd20));
  assign max_duty_limit = derate_active ? 8'd128 : 8'd255;
  assign motor_en       = contactor_on && (!fault_flag);

  // 3. Instantiate Closed-Loop Motor PI + PWM Module
  pwm_pi_controller u_motor (
    .clk        (clk),
    .rst        (rst),
    .enable     (motor_en),
    .ref_speed  (ref_speed),
    .meas_speed (meas_speed),
    .max_duty   (max_duty_limit),
    .duty_cycle (duty_mon),
    .pwm_out    (pwm_out)
  );

endmodule