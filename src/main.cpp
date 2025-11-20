#include <Arduino.h>
#include <PS5BT.h>
#include <usbhub.h>
#ifdef dobogusinclude
#include <spi4teensy3.h>
#endif
#include <SPI.h>

// ==============================================================================
//                     DEFINES – Giao thức và các tham số
// ==============================================================================

#define START_BYTE  0x99

#define SIZE_OF_UART_DATA 8

#define VELOCITY_MAX  2.5

#define SAFE_ZONE     25

uint8_t ANG_0[4]  = {0x00, 0x00, 0x00, 0x00}; 
uint8_t ANG_45[4] = {0x00, 0x00, 0x34, 0x42}; 
uint8_t ANG_n45[4]= {0x00, 0x00, 0x34, 0xC2}; 
uint8_t ANG_90[4] = {0x00, 0x00, 0xB4, 0x42}; 

typedef enum
{
  GENERAL_ID,
  SENSOR_ID,
  BASE_ID,
  ODRIVE_ID
}Target_ID;

typedef enum
{
  BASE_REQUEST,
  BASE_CLR_ERR,
  BASE_SET_VEL = 0x0E,
  BASE_SWERE_ANG,
  BASE_SET_ANGLE,
  BASE_FSM_STATE
}Base_Cmd;

typedef enum 
{
  BASE_REQ_IDLE,
  BASE_REQ_CLOSE_LOOP,
  BASE_REQ_HOMING,
  BASE_REQ_CALIB,
  BASE_REQ_MANUAL_MODE  = 0x0A,
  BASE_REQ_SEMI_MODE,
  BASE_REQ_ROS_ROTATE,  
  BASE_REQ_PUSHBALL,
  BASE_REQ_STOP         = 0x0F,
}Base_Request_Cmd;

#define BASE_CLEAR_ERROR 0x00

typedef enum 
{
  BASE_SET_ANG_TO_ZERO,
  BASE_SET_ANG_TURN_LEFT,
  BASE_SET_ANG_TURN_RIGHT,
  BASE_SET_ANG_STOP_TURN,
  BASE_SET_ANG_ASSIGN_VAL
}Base_Set_Ang_Cmd;

typedef enum 
{
  FSM_STATE_IDLE,
  FSM_STATE_GO_BACK,
  FSM_STATE_GO_STRAIGHT,
  FSM_STATE_180_ROTATE = 0x05
}Base_FSM_State_Cmd;

typedef enum 
{
  IMU_REQUEST,
  ENCODER_REQUEST = 0x02
}Sensor_Cmd;

typedef enum 
{
  SENSOR_START,
  SENSOR_RESET,
  SENSOR_STOP
}Sensor_Request_Cmd;

typedef enum
{
  TRANSMIT_FAILED,
  TRANSMIT_SUCCESSED
}Feedback_Value;

typedef enum
{
  MANUAL,
  SEMIAUTO,
  ROS_ROTATE
}Controller_Mode;

typedef struct
{
  uint8_t start_byte;
  uint8_t target_id;
  uint8_t cmd_id;
  uint8_t checksum;
  uint8_t msg_len;
  uint8_t data[SIZE_OF_UART_DATA];
}UART_Message;

typedef struct 
{
  uint8_t current_value;
  uint8_t last_value;
  float   vel_percent;
}Trigger_StructTypeDef;

typedef struct 
{
  uint8_t x_value;
  uint8_t y_value;
  uint8_t is_moving;
  float   angle;
}Joystick_StructTypeDef;

typedef struct 
{
  uint8_t       button_current;
	uint8_t       button_last;
	uint8_t       is_press_time_out;
	ButtonEnum    button_name;
  UART_Message  uart_msg;
}Button_StructTypeDef;

typedef struct 
{
  Button_StructTypeDef    l1;
  Button_StructTypeDef    r1;
  Button_StructTypeDef    l3;
  Button_StructTypeDef    r3;
  Button_StructTypeDef    up;
  Button_StructTypeDef    left;
  Button_StructTypeDef    right;
  Button_StructTypeDef    triangle;
  Button_StructTypeDef    circle;
  Button_StructTypeDef    square;
  Button_StructTypeDef    cross;
  Button_StructTypeDef    touch_pad;
}Button_ArrayTypeDef;

typedef struct 
{
  Trigger_StructTypeDef   right_trigger;
  Trigger_StructTypeDef   left_trigger;

  Joystick_StructTypeDef  left_joystick;
  Joystick_StructTypeDef  right_joystick;
  
  Button_ArrayTypeDef     button;

  UART_Message            button_uart_msg;
  UART_Message            uart_msg;

  Controller_Mode         mode;
  float                   velocity;
}Controller_HandleTypedef;

// ==============================================================================
//             Biến toàn cục dùng cho giao tiếp PS5 & điều khiển
// ==============================================================================
USB Usb;
BTD Btd(&Usb);
PS5BT PS5(&Btd, PAIR);

bool printAngle = false, printTouch = false;
uint16_t lastMessageCounter = -1;
uint8_t player_led_mask = 0;
bool microphone_led = false;
uint32_t ps_timer;

int previousL2Value = 0;
int previousR2Value = 0;

uint8_t button_l3_id[]    = {SENSOR_ID, SENSOR_ID};
uint8_t button_l3_cmd[]   = {IMU_REQUEST, ENCODER_REQUEST};
uint8_t button_l3_func[]  = {SENSOR_RESET, SENSOR_RESET};

uint8_t button_touch_pad_id[]    = {BASE_ID, BASE_ID};
uint8_t button_touch_pad_cmd[]   = {BASE_REQUEST, BASE_REQUEST};
uint8_t button_touch_pad_func[]  = {BASE_REQ_STOP, BASE_REQ_IDLE};

Controller_HandleTypedef controller;


// ==============================================================================
//              Các hàm hỗ trợ đóng gói và gửi gói tin
// ==============================================================================


// ------------------------------------------------------------------------------
//              Hàm khởi tạo chạy trong setup
// ------------------------------------------------------------------------------

// Khởi tạo gói tin UART
void UART_Message_Init(UART_Message *uart_msg)
{
  uart_msg->msg_len     = 4 + sizeof(uart_msg->data)/sizeof(uint8_t);
  uart_msg->start_byte  = START_BYTE;
  uart_msg->target_id   = 0xFF;
  uart_msg->cmd_id      = 0xFF;
  uart_msg->checksum    = 0xFF;
}

//Khởi tạo giá trị trigger
void Button_Init(Button_StructTypeDef *button, ButtonEnum button_name)
{
  button->button_name = button_name;
}

//Khởi tạo giá trị trigger
void Trigger_Init(Trigger_StructTypeDef *trigger)
{
  trigger->current_value  = 0;
  trigger->last_value     = 0;    
}

//Khởi tạo tay cầm
void Controller_Init(void)
{
  Trigger_Init(&controller.left_trigger);
  Trigger_Init(&controller.right_trigger);

  Button_Init(&controller.button.l1,        L1);
  Button_Init(&controller.button.r1,        R1);
  Button_Init(&controller.button.l3,        L3);
  Button_Init(&controller.button.r3,        R3);
  Button_Init(&controller.button.up,        UP);
  Button_Init(&controller.button.left,      LEFT);
  Button_Init(&controller.button.right,     RIGHT);
  Button_Init(&controller.button.triangle,  TRIANGLE);
  Button_Init(&controller.button.square,    SQUARE);
  Button_Init(&controller.button.circle,    CIRCLE);
  Button_Init(&controller.button.cross,     CROSS);
  Button_Init(&controller.button.touch_pad, TOUCHPAD);

  UART_Message_Init(&controller.uart_msg);
  UART_Message_Init(&controller.button_uart_msg);
  controller.velocity = 0;
  controller.mode     = MANUAL;
}

// ------------------------------------------------------------------------------
//              Hàm xử lí gói tin UART
// ------------------------------------------------------------------------------
//TÍnh checksum cho gói tin
void UART_Msg_Checksum_Calc(UART_Message *uart_msg)
{
  uart_msg->checksum = uart_msg->start_byte + uart_msg->target_id + uart_msg->cmd_id;
  for (int i = 0; i < uart_msg->msg_len - 4; i++)
  {
    uart_msg->checksum += uart_msg->data[i];
  }
}

void Create_UART_Msg(UART_Message *uart_msg, uint8_t target_id, uint8_t cmd_id)
{
  uart_msg->start_byte  = START_BYTE;
  uart_msg->msg_len     = 4 + sizeof(uart_msg->data)/sizeof(uint8_t);
  uart_msg->target_id   = target_id;
  uart_msg->cmd_id      = cmd_id;

}

void Send_UART_Msg(UART_Message *uart_msg)
{
  uint8_t uart_cmd[uart_msg->msg_len];
  UART_Msg_Checksum_Calc(uart_msg);
  uart_cmd[0] = uart_msg->start_byte;
  uart_cmd[1] = uart_msg->target_id;
  uart_cmd[2] = uart_msg->cmd_id;
  uart_cmd[3] = uart_msg->checksum;

  for (int i = 4; i < uart_msg->msg_len; i++)
  {
    uart_cmd[i] = uart_msg->data[i - 4];
  }
  Serial.write(uart_cmd, uart_msg->msg_len);
  
}
// ------------------------------------------------------------------------------
//              Hàm xử lí trong vòng lặp
// ------------------------------------------------------------------------------

bool Button_Click_Handle(Button_StructTypeDef *button, uint8_t target_id, uint8_t cmd_id, uint8_t button_func)
{
  if (PS5.getButtonClick(button->button_name))
  {
    Create_UART_Msg(&button->uart_msg, target_id, cmd_id);

    button->uart_msg.data[0] = button_func;

    for (int i = 1; i < button->uart_msg.msg_len - 4; i++)
    {
      button->uart_msg.data[i] = 0;
    }

    Send_UART_Msg(&button->uart_msg);

    return 1;
  }
  return 0;
}

bool Button_Click_Send_Array_Handle(Button_StructTypeDef *button, uint8_t target_id, uint8_t cmd_id, uint8_t button_func, uint8_t array[4])
{
  if (PS5.getButtonClick(button->button_name))
  {
    Create_UART_Msg(&button->uart_msg, target_id, cmd_id);

    button->uart_msg.data[0] = button_func;
    button->uart_msg.data[1] = array[0];
    button->uart_msg.data[2] = array[1];
    button->uart_msg.data[3] = array[2];
    button->uart_msg.data[4] = array[3];

    for (int i = 5; i < button->uart_msg.msg_len - 4; i++)
    {
      button->uart_msg.data[i] = 0;
    }

    Send_UART_Msg(&button->uart_msg);

    return 1;
  }
  return 0;
}

bool Button_Click_MultiTask_Handle(Button_StructTypeDef *button, uint8_t *atarget_id, uint8_t *acmd_id, uint8_t *abutton_func)
{
  if (PS5.getButtonClick(button->button_name))
  {
    for (uint8_t i = 0; i < sizeof(abutton_func)/sizeof(uint8_t); i++)
    {
      Create_UART_Msg(&button->uart_msg, atarget_id[i], acmd_id[i]);

      button->uart_msg.data[0] = abutton_func[i];

      for (int j = 1; j < button->uart_msg.msg_len - 4; j++)
      {
        button->uart_msg.data[j] = 0;
      }

      Send_UART_Msg(&button->uart_msg);
    }
    return 1;
  }
  return 0;
}

//
void Button_Press_Handle(Button_StructTypeDef *button, uint8_t target_id, uint8_t cmd_id, uint8_t button_func, uint8_t release_func)
{
  button->button_current = PS5.getButtonPress(button->button_name);
  if (button->button_current !=  button->button_last)
  {
    if (button->button_current)
		{
			Create_UART_Msg(&button->uart_msg, target_id, cmd_id);
      button->uart_msg.data[0] = button_func;

      for (int i = 1; i < button->uart_msg.msg_len - 4; i++)
      {
        button->uart_msg.data[i] = 0;
      }
      Send_UART_Msg(&button->uart_msg);
		}
		else
		{
			Create_UART_Msg(&button->uart_msg, target_id, cmd_id);
      button->uart_msg.data[0] = release_func;

      for (int i = 1; i < button->uart_msg.msg_len - 4; i++)
      {
        button->uart_msg.data[i] = 0;
      }
      Send_UART_Msg(&button->uart_msg);
		}
		button->button_last = button->button_current;
  }
}



//Đọc giá trị trigger của tay cầm
void Trigger_Value_Update(Controller_HandleTypedef *controller)
{
  controller->right_trigger.current_value = PS5.getAnalogButton(R2);
  controller->left_trigger.current_value  = PS5.getAnalogButton(L2);
}

//Quy đổi giá trị trigger về phần trăm vận tốc (0->255 => 0%->100%)
//Hàm chỉ đổi khi có thay đổi ở giá trị trigger
bool Trigger_Val_To_Vel_Percent(Trigger_StructTypeDef *trigger)
{
  //Nếu trigger có thay đổi
  if (trigger->current_value != trigger->last_value)
  {
    trigger->vel_percent = trigger->current_value / 255.0f;
    trigger->last_value = trigger->current_value;
    return 1;
  }
  return 0;
}

void Float_To_UART_Msg(Controller_HandleTypedef *controller, float value)
{
  uint32_t *float_raw = (uint32_t *)&value;
  controller->uart_msg.data[0] = (*float_raw >> 0)  & 0xFF;
  controller->uart_msg.data[1] = (*float_raw >> 8)  & 0xFF;
  controller->uart_msg.data[2] = (*float_raw >> 16) & 0xFF;
  controller->uart_msg.data[3] = (*float_raw >> 24) & 0xFF;
  for (int i = 4; i < controller->uart_msg.msg_len - 4; i++)
  {
    controller->uart_msg.data[i] = 0;
  }
}

//Xử lí gửi vận tốc qua từ trigger
void Velocity_Handle(Controller_HandleTypedef *controller)
{
  //Cập nhật giá trị trigger
  Trigger_Value_Update(controller);

  //Nếu trigger có thay đổi gửi giá trị vận tốc mới
  if (Trigger_Val_To_Vel_Percent(&controller->left_trigger) || Trigger_Val_To_Vel_Percent(&controller->right_trigger))
  {
    controller->velocity = (controller->right_trigger.vel_percent - controller->left_trigger.vel_percent) * VELOCITY_MAX;

    //Bắt đầu tạo gói tin UART
    Create_UART_Msg(&controller->uart_msg, BASE_ID, BASE_SET_VEL);
    
    //Nạp giá trị vận tốc vào gói tin UART
    Float_To_UART_Msg(controller, controller->velocity);

    //Gửi gói tin UART
    Send_UART_Msg(&controller->uart_msg);
  }
}

void Joystick_Value_Update(Joystick_StructTypeDef *joystick, AnalogHatEnum hat_x, AnalogHatEnum hat_y)
{
  joystick->x_value = PS5.getAnalogHat(hat_x);
  joystick->y_value = PS5.getAnalogHat(hat_y);
}

void Joystick_Angle_Update(Joystick_StructTypeDef *joystick)
{
  int16_t new_x = joystick->x_value	- 127;
  int16_t new_y = joystick->y_value	- 127;
  joystick->angle = atan2(new_x, -new_y) * 180.0 / PI;
}

void Left_Joystick_Handle(Controller_HandleTypedef *controller)
{
  Joystick_Value_Update(&controller->left_joystick, LeftHatX, LeftHatY);
  if (abs(controller->left_joystick.x_value - 127) > SAFE_ZONE || abs(controller->left_joystick.y_value - 127) > SAFE_ZONE)
  {
    Joystick_Angle_Update(&controller->left_joystick);

    Create_UART_Msg(&controller->uart_msg, BASE_ID, BASE_SWERE_ANG);

    Float_To_UART_Msg(controller, controller->left_joystick.angle);

    Send_UART_Msg(&controller->uart_msg);
    controller->left_joystick.is_moving = 1;
  }
}

void Right_Joystick_Handle(void)
{
  Joystick_Value_Update(&controller.right_joystick, RightHatX, RightHatY);
  if (abs(controller.right_joystick.x_value - 127) > SAFE_ZONE || abs(controller.right_joystick.y_value - 127) > SAFE_ZONE)
  {
    Joystick_Angle_Update(&controller.right_joystick);

    Create_UART_Msg(&controller.uart_msg, BASE_ID, BASE_SWERE_ANG);

    Float_To_UART_Msg(&controller, controller.right_joystick.angle);

    Send_UART_Msg(&controller.uart_msg);
    controller.right_joystick.is_moving = 1;
  }
}

void Left_Joystick_Release_Handle(void)
{
  if (controller.left_joystick.is_moving == 0)
  {
    if (controller.left_joystick.angle != 0)
    {
      controller.left_joystick.angle = 0;
      Create_UART_Msg(&controller.uart_msg, BASE_ID, BASE_SWERE_ANG);

      Float_To_UART_Msg(&controller, controller.left_joystick.angle);

      Send_UART_Msg(&controller.uart_msg);
    }
  }
  controller.left_joystick.is_moving = 0;
}

void Right_Joystick_Release_Handle(void)
{
  if (controller.right_joystick.is_moving == 0)
  {
    if (controller.right_joystick.angle != 0)
    {
      controller.right_joystick.angle = 0;
      Create_UART_Msg(&controller.uart_msg, BASE_ID, BASE_SWERE_ANG);

      Float_To_UART_Msg(&controller, controller.right_joystick.angle);

      Send_UART_Msg(&controller.uart_msg);
    }
  }
  controller.right_joystick.is_moving = 0;
}

void setup()
{
  Serial.begin(115200);
#if !defined(__MIPSEL__)
  while (!Serial)
    ; // Wait for serial port to connect - used on Leonardo, Teensy and other boards with built-in USB CDC serial connection
#endif
  if (Usb.Init() == -1)
  {
    while (1)
      ; // Halt
  }
  Controller_Init();
}

void loop()
{
  Usb.Task();

  if (PS5.connected() && lastMessageCounter != PS5.getMessageCounter())
  {
    lastMessageCounter = PS5.getMessageCounter();
    if (PS5.getButtonPress(OPTIONS))
    {
      if (Button_Click_Handle(&controller.button.left,    BASE_ID,  BASE_REQUEST, BASE_REQ_MANUAL_MODE))
      {
        controller.mode = MANUAL;
      }
      if (Button_Click_Handle(&controller.button.up,  BASE_ID,  BASE_REQUEST, BASE_REQ_SEMI_MODE))
      {
        controller.mode = SEMIAUTO;
      }
      if (Button_Click_Handle(&controller.button.right, BASE_ID,  BASE_REQUEST, BASE_REQ_ROS_ROTATE))
      {
        controller.mode = ROS_ROTATE;
      }
    }
    else
    {
      switch(controller.mode)
      {
        case MANUAL:
          Velocity_Handle(&controller);

          //Left_Joystick_Handle(&controller);
          //Left_Joystick_Release_Handle();
          Right_Joystick_Handle();
          Right_Joystick_Release_Handle();
  
          Button_Click_Handle(&controller.button.l1,        BASE_ID,    BASE_REQUEST,   BASE_REQ_IDLE);
          Button_Click_Handle(&controller.button.r1,        BASE_ID,    BASE_REQUEST,   BASE_REQ_CLOSE_LOOP);
          Button_Click_Handle(&controller.button.triangle,  BASE_ID,    BASE_REQUEST,   BASE_REQ_PUSHBALL);
          Button_Click_Handle(&controller.button.r3,        BASE_ID,    BASE_REQUEST,   BASE_REQ_HOMING);
          Button_Click_Handle(&controller.button.cross,     BASE_ID,    BASE_CLR_ERR,   BASE_CLEAR_ERROR);
          Button_Click_Handle(&controller.button.up,        BASE_ID,    BASE_SET_ANGLE, BASE_SET_ANG_TO_ZERO);
  
          Button_Press_Handle(&controller.button.left,      BASE_ID,    BASE_SET_ANGLE, BASE_SET_ANG_TURN_LEFT,   BASE_SET_ANG_STOP_TURN);
          Button_Press_Handle(&controller.button.right,     BASE_ID,    BASE_SET_ANGLE, BASE_SET_ANG_TURN_RIGHT,  BASE_SET_ANG_STOP_TURN);
  
          Button_Click_MultiTask_Handle(&controller.button.l3, button_l3_id, button_l3_cmd, button_l3_func);
        break;

        case SEMIAUTO:
          Button_Click_Handle(&controller.button.triangle,  BASE_ID,  BASE_FSM_STATE, FSM_STATE_IDLE);
          Button_Click_Handle(&controller.button.circle,    BASE_ID,  BASE_FSM_STATE, FSM_STATE_GO_BACK);
          Button_Click_Handle(&controller.button.cross,     BASE_ID,  BASE_FSM_STATE, FSM_STATE_GO_STRAIGHT);
          Button_Click_Handle(&controller.button.square,    BASE_ID,  BASE_FSM_STATE, FSM_STATE_180_ROTATE);
          Button_Click_Handle(&controller.button.cross,     BASE_ID,    BASE_CLR_ERR,   BASE_CLEAR_ERROR);
          Button_Click_Handle(&controller.button.r1,        BASE_ID,    BASE_REQUEST,   BASE_REQ_CLOSE_LOOP);
          Button_Click_MultiTask_Handle(&controller.button.l3, button_l3_id, button_l3_cmd, button_l3_func);
          if (Button_Click_Handle(&controller.button.touch_pad, BASE_ID,  BASE_REQUEST, BASE_REQ_STOP))
          {
            controller.mode = MANUAL;
          }
        break;

        case ROS_ROTATE:
          Button_Click_Send_Array_Handle(&controller.button.triangle,  BASE_ID,  BASE_SET_ANGLE, BASE_SET_ANG_ASSIGN_VAL, ANG_0);
          Button_Click_Send_Array_Handle(&controller.button.circle,    BASE_ID,  BASE_SET_ANGLE, BASE_SET_ANG_ASSIGN_VAL, ANG_45);
          Button_Click_Send_Array_Handle(&controller.button.cross,     BASE_ID,  BASE_SET_ANGLE, BASE_SET_ANG_ASSIGN_VAL, ANG_90);
          Button_Click_Send_Array_Handle(&controller.button.square,    BASE_ID,  BASE_SET_ANGLE, BASE_SET_ANG_ASSIGN_VAL, ANG_n45);
          Button_Click_Handle(&controller.button.cross,     BASE_ID,    BASE_CLR_ERR,   BASE_CLEAR_ERROR);
          Button_Click_Handle(&controller.button.r1,        BASE_ID,    BASE_REQUEST,   BASE_REQ_CLOSE_LOOP);
          Button_Click_MultiTask_Handle(&controller.button.l3, button_l3_id, button_l3_cmd, button_l3_func);
          if (Button_Click_Handle(&controller.button.touch_pad, BASE_ID,  BASE_REQUEST, BASE_REQ_STOP))
          {
            controller.mode = MANUAL;
          }
        break;
      }

      

    }
    

    // Hold the PS button for 1 second to disconnect the controller
    // This prevents the controller from disconnecting when it is reconnected,
    // as the PS button is sent when it reconnects
    if (PS5.getButtonPress(PS))
    {
      if (millis() - ps_timer > 1000)
        PS5.disconnect();
    }
    else
      ps_timer = millis();
    /*if (PS5.getButtonClick(CREATE))
      Serial.print(F("CRT\n"));
    if (PS5.getButtonClick(OPTIONS))
      Serial.print(F("OPT\n"));
    if (PS5.getButtonClick(TOUCHPAD))
      Serial.print(F("TPD\n"));
    if (PS5.getButtonClick(L1))
      Serial.print(F("L1\n"));
    if (PS5.getButtonClick(R1))
      Serial.print(F("R1\n"));
    if (PS5.getButtonClick(L3))
      Serial.print(F("L3\n"));
    if (PS5.getButtonClick(R3))
      Serial.print(F("R3\n"));
    if (PS5.getButtonClick(UP))
      Serial.print(F("DU\n"));
    if (PS5.getButtonClick(DOWN))
      Serial.print(F("DD\n"));*/
    /*if (PS5.getButtonClick(TRIANGLE))
      Serial.print(F("GT\n"));
    if (PS5.getButtonClick(CIRCLE))
      Serial.print(F("GC\n"));
    if (PS5.getButtonClick(CROSS))
      Serial.print(F("GX\n"));
    if (PS5.getButtonClick(SQUARE))
      Serial.print(F("GS\n"));*/
  }
}

// ==============================================================================
//                           Chi tiết các hàm
// ==============================================================================
