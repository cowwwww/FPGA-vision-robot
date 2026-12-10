module board_adapters_top #(parameter integer MAX_MMPS=100,PWM_LOAD_BOOST=0,MIN_RUN_PWM=24,MAX_PWM=60,MIN_TURN_PWM=0,LINEAR_FROM_MIN=0,START_PWM=0,START_PACKETS=0,REARM_PACKETS=5)(
 input logic clk,reset,inhibit,href,vsync,
 input logic [7:0] data,
 input logic signed [15:0] left,right,
 output wire signed [15:0] sent_left_mmps,sent_right_mmps,
 output wire tx,packet_done,packet_zero,pixel_valid,sof,eof,frame_abort,
 output wire [7:0] gray,
 output wire [15:0] rgb565,
 output wire [8:0] x,
 output wire [7:0] y
);
 chassis_json_tx #(.CLKS_PER_BIT(4),.PERIOD_CLKS(2000),.MAX_MMPS(MAX_MMPS),.PWM_LOAD_BOOST(PWM_LOAD_BOOST),.MIN_RUN_PWM(MIN_RUN_PWM),.MAX_PWM(MAX_PWM),.MIN_TURN_PWM(MIN_TURN_PWM),.LINEAR_FROM_MIN(LINEAR_FROM_MIN),.START_PWM(START_PWM),.START_PACKETS(START_PACKETS),.REARM_PACKETS(REARM_PACKETS)) transport(
  .clk,.reset,.inhibit,.left,.right,.tx,.busy(),.packet_done,.packet_zero,.sent_left_mmps,.sent_right_mmps);
 camera_to_qvga camera(.pclk(clk),.reset,.href,.vsync,.data,.pixel_valid,.sof,.eof,.frame_abort,.frame_start(),.gray,.x,.y,.rgb565);
endmodule
