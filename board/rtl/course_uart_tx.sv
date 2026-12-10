// Ed Major Project chassis V2026.2, Lesson 3 UART transmitter.
// Renamed to avoid the project's other UART. Comments shortened.
module course_uart_tx #(
 parameter CLKS_PER_BIT=434,BITS_N=8,PARITY_TYPE=0
)(
 input logic clk,rst,
 input logic [BITS_N-1:0] data_tx,
 input logic valid,
 output logic uart_out,ready
);
 logic [BITS_N-1:0] data_tx_temp;
 logic [$clog2(BITS_N)-1:0] bit_n;
 logic [$clog2(CLKS_PER_BIT)-1:0] cycle_counter;
 wire baud_trigger=cycle_counter==$clog2(CLKS_PER_BIT)'(CLKS_PER_BIT-1);
 wire parity=(PARITY_TYPE==2) ? ^data_tx_temp:~^data_tx_temp;
 typedef enum logic [2:0] {IDLE,START_BIT,DATA_BITS,PARITY_BIT,STOP_BIT} state_t;
 state_t current_state,next_state;
 always_comb begin
  case(current_state)
   IDLE:next_state=valid ? START_BIT:IDLE;
   START_BIT:next_state=baud_trigger ? DATA_BITS:START_BIT;
   DATA_BITS:next_state=(baud_trigger && integer'(bit_n)==BITS_N-1) ?
     ((PARITY_TYPE>0) ? PARITY_BIT:STOP_BIT):DATA_BITS;
   PARITY_BIT:next_state=baud_trigger ? STOP_BIT:PARITY_BIT;
   STOP_BIT:next_state=baud_trigger ? IDLE:STOP_BIT;
   default:next_state=IDLE;
  endcase
 end
 always_ff @(posedge clk)begin
  if(rst)begin current_state<=IDLE;data_tx_temp<=0;bit_n<=0;cycle_counter<=0;end
  else begin
   current_state<=next_state;
   cycle_counter<=baud_trigger ? 0:cycle_counter+1'b1;
   case(current_state)
    IDLE:begin data_tx_temp<=data_tx;bit_n<=0;cycle_counter<=0;end
    DATA_BITS:if(baud_trigger)bit_n<=bit_n+1'b1;
    default:begin end
   endcase
  end
 end
 always_comb begin
  uart_out=1;ready=0;
  case(current_state)
   IDLE:ready=~rst;
   DATA_BITS:uart_out=data_tx_temp[bit_n];
   START_BIT:uart_out=0;
   PARITY_BIT:uart_out=parity;
   default:begin end
  endcase
 end
endmodule
