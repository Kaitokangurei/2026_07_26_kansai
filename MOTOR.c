/*
 * MOTOR.c
 *
 *  Created on: Nov 25, 2024
 *      Author: lingm
 */

#include "define.h"
#include "tim.h"
#include "stdio.h"
#include "stdlib.h"
#include "stm32f4xx_hal.h"
#include "PID.h"
#include "PL_encoder.h"

#include "SPEAKER.h"
#include "led_control.h"
#include "lsm6dsr.h"
#include "math.h"
#include "MOTOR.h"
#include "main.h"
#include "wall.h"
#include "log.h"

typedef struct {
    float v_sta;
    float v_max;
    float v_end;
    float dist;

    float acc_low;  // 低速域の加速度
    float acc_mid;  // 中速域の加速度
    float acc_high; // 高速域の加速度

    float v_thresh_1; // low -> mid に切り替わる速度
    float v_thresh_2; // mid -> high に切り替わる速度

} MotorProfile;

int senkai_flag=0;

#define Counter_Period 100

float Gv;
float Gt;
float Gx;
float Ga;
float Gomega;
float Gomega_acc;
float Gdegree;
float Measure_degree;

float Motor_PWM_L,Motor_PWM_R;
float duty_ratio_L, duty_ratio_R;
float ff_duty_ratio_L, ff_duty_ratio_R;
int motor_stop_flag;
int failsafe_flag;

int FUN_MOTOR_flag;
int v_end_flag;
int omega_end_flag;

void Motor_PWM_Generate() {
    float current_limit;
    if ((FUN_MOTOR_flag == 1 || FUN_MOTOR_flag == 2)&&(Ga>=20000||Gv>=5100)) {
        current_limit = 0.90f;
    }else if (FUN_MOTOR_flag == 1 || FUN_MOTOR_flag == 2) {
        current_limit = 0.80f;
    }  else if (FUN_MOTOR_flag == 3 || FUN_MOTOR_flag == 4) {
        current_limit = 0.50f;
    } else {
        current_limit = 0.50f;
    }

    if (failsafe_flag == 1 || motor_stop_flag == 1) {
        duty_ratio_L = 0.0f;
        duty_ratio_R = 0.0f;
    }
    if (duty_ratio_L >  current_limit) duty_ratio_L =  current_limit;
    if (duty_ratio_L < -current_limit) duty_ratio_L = -current_limit;
    if (duty_ratio_R >  current_limit) duty_ratio_R =  current_limit;
    if (duty_ratio_R < -current_limit) duty_ratio_R = -current_limit;

    Motor_PWM_L = Counter_Period * duty_ratio_L;
    Motor_PWM_R = Counter_Period * duty_ratio_R;

    if (Motor_PWM_L > 0) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, fabs(Motor_PWM_L));
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, fabs(Motor_PWM_L));
    }

    if (Motor_PWM_R > 0) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, fabs(Motor_PWM_R));
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, fabs(Motor_PWM_R));
    }
}
void Motor_Setup() {
    HAL_GPIO_WritePin(MOTOR_ENABLE_L_GPIO_Port,MOTOR_ENABLE_L_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_ENABLE_R_GPIO_Port,MOTOR_ENABLE_R_Pin, GPIO_PIN_SET);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    failsafe_flag=0;
    motor_stop_flag =0;
}

void Motor_PWM_Stop(){
    HAL_GPIO_WritePin(MOTOR_ENABLE_L_GPIO_Port,MOTOR_ENABLE_L_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_ENABLE_R_GPIO_Port,MOTOR_ENABLE_R_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    motor_stop_flag =1;

    //PlayDoReMi();
}

static int32_t current_duty = 0; // 0〜100 (%) で管理

void FUN_control(void) {

    static uint16_t count = 0;
    count++;

    if(count < 5) return;   // 5回に1回だけ更新
    count = 0;

    int32_t target_duty = 0; // 0〜100 (%) で指定

    switch (FUN_MOTOR_flag) {
        case 0: target_duty = 0;  break;
        case 1: target_duty = 60; break; // 50%
        case 2: target_duty = 20; break; // 20%
        case 3: target_duty = 30; break; // 30%
        case 4: target_duty = 50; break; // 50%
        case 5: target_duty = 80; break; // 50%
        default: target_duty = 0; break;
    }

    if(failsafe_flag == 1) target_duty = 0;

    // 【ポイント】
    // 0〜100% の間を動くため、STEP = 1 のままで元の挙動（スルーレート）を維持できます。
    const int32_t STEP = 1;

    if (current_duty < target_duty) {
        current_duty += STEP;
        if (current_duty > target_duty) current_duty = target_duty;
    }
    else if (current_duty > target_duty) {
        current_duty -= STEP;
        if (current_duty < target_duty) current_duty = target_duty;
    }

    // 【変更点】0〜100(%) の値を、現在のARRに応じたレジスタ値に変換する
    // 例: ARRが 1999 の場合、(1999 + 1) * current_duty / 100 となり、最大2000に変換されます。
    uint32_t arr_val = __HAL_TIM_GET_AUTORELOAD(&htim3);
    uint32_t compare_val = (arr_val + 1) * current_duty / 100;

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, compare_val);
}

void FUN_PWM_Setup(void) {

        HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
        FUN_MOTOR_flag = 1;
        FUN_PID_flag=0;
}

void FUN_PWM_Generate() {
    //FUN_PWM_Setup();
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 30);
}

void FUN_PWM_Stop(void) {
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
    FUN_MOTOR_flag = 0;
    FUN_PID_flag=0;

}

void Motor_Control_Main(void)
{
	if(FUN_PID_flag==0){
		if (PID_flag==1){
			PID_Enc(Gv);
		}else if (PID_flag==2){
			PID_Turn_Enc(Gv);
			//PID_Enc(wall_distance_move());
		}else if (PID_flag==3){//turn
			PID_Turn_Enc(Gv);
		}else if (PID_flag==4){//turn
			wall_distance_move();
			PID_Turn_Enc(Gv);
		}else if (PID_flag==5){//turn
			wall_distance_move();
			PID_stra=0;
		}

		switch (PID_turn_flag) {
			case 1:
				PID_Gyro(Gomega+PID_wall);
				break;
			case 2:
				PID_SLALOM_Gyro(Gomega);
				break;
			case 3:
				PID_TURN_Gyro(Gomega);
				break;
			default:
				PID_turn = 0;
				break;
            }
	}else if(FUN_MOTOR_flag==1||FUN_MOTOR_flag==2||FUN_MOTOR_flag==5){
		if (PID_flag==1) {//==1出ないとダメ
			PID_FUN_Enc(Gv);
		}else if (PID_flag==2){
			PID_Turn_FUN_Enc(Gv);
		}else if (PID_flag==3){//turn
			PID_Turn_FUN_Enc(Gv);
		}

		switch (PID_turn_flag) {
			case 1:
				PID_FUN_Gyro(Gomega+PID_wall);
				break;
			case 2:
				PID_FUN_SLALOM_Gyro(Gomega);
				break;
			case 3:
				PID_FUN_TURN_Gyro(Gomega);
				break;
			default:
				PID_turn = 0;
				break;
			}
		}
	else if(FUN_MOTOR_flag==3||FUN_MOTOR_flag==4){
		if (PID_flag==1) {
			PID_FUN_tansaku_Enc(Gv);
		}else if (PID_flag==2){//kabeate
			PID_Turn_FUN_tansaku_Enc(Gv);
		}else if (PID_flag==3){//turn
			PID_Turn_FUN_tansaku_Enc(Gv);
		}


			switch (PID_turn_flag) {
				case 1:
					PID_FUN_tansaku_Gyro(Gomega+PID_wall);
					break;
				case 2:
					PID_FUN_SLALOM_tansaku_Gyro(Gomega);
					break;
				case 3:
					PID_FUN_TURN_tansaku_Gyro(Gomega);
					break;
				default:
					PID_turn = 0;
					break;
				}
			}
}


void Motor_Task(void)

{

	Encorder_Speed_Calculate();
	duty_ratio_L =0;
	duty_ratio_R =0;
	Motor_Control_Main();

	float left_output = PID_stra - PID_turn; //- PID_wall;
	float right_output = PID_stra + PID_turn; //+ PID_wall;

	if(PID_turn_flag==1){//straight
		calculate_duty_ratio(left_output, right_output, Ga, Ga);
	}else if(PID_turn_flag==2){//slalom
		calculate_duty_ratio(left_output, right_output, -Gomega_acc,+Gomega_acc);
	}else if(PID_turn_flag==3){//turn
		calculate_duty_ratio(left_output, right_output, -Gomega_acc,+Gomega_acc);
	}else{
		calculate_duty_ratio(left_output, right_output, 0, 0);
	}
	Feedforward_control();
	duty_ratio_L +=ff_duty_ratio_L;
	duty_ratio_R +=ff_duty_ratio_R;
    // デューティ比の制限
    if (duty_ratio_L > 0.99f) {
        duty_ratio_L = 0.99f;
    }
    if (duty_ratio_R > 0.99f) {
        duty_ratio_R = 0.99f;
    }
    if (duty_ratio_L < -0.99f) {
        duty_ratio_L = -0.99f;
    }
    if (duty_ratio_R < -0.99f) {
        duty_ratio_R = -0.99f;
    }
	Motor_PWM_Generate();

}



void Feedforward_control(){
    // 度(deg) を ラジアン(rad) に変換
    float Gomega_rad = (Gomega+PID_wall) * PI / 180.0f;
    float Gomega_acc_rad = Gomega_acc * PI / 180.0f;

    float half_width_mm = (TreadWidth * 1000.0f) / 2.0f;

    // ラジアン版の角速度を使って目標速度を計算
    float target_v_L = Gv - (Gomega_rad * half_width_mm);
    float target_v_R = Gv + (Gomega_rad * half_width_mm);

    float target_a_L = Ga - (Gomega_acc_rad * half_width_mm);
    float target_a_R = Ga + (Gomega_acc_rad * half_width_mm);

    Feedforward_calculate_duty_ratio(target_v_L, target_v_R, target_a_L, target_a_R);
}



void Feedforward_calculate_duty_ratio(float v_L_mm, float v_R_mm, float acc_L_mm, float acc_R_mm) {

	const float Ks = 0.04f; // 摩擦補償（デッドゾーン）



	// 1. mm 単位から m 単位へ変換

	float v_L_m = v_L_mm / 1000.0f;

	float v_R_m = v_R_mm / 1000.0f;

	float a_L_m = acc_L_mm / 1000.0f;

	float a_R_m = acc_R_mm / 1000.0f;



	float r = Tire_dia / 2.0f; // タイヤ半径(m)



	float torque_L = (m * a_L_m / 2.0f) * r / reduction_ratio;

	float torque_R = (m * a_R_m / 2.0f) * r / reduction_ratio;



	float V_torque_L = (torque_L * R) / kT;

	float V_torque_R = (torque_R * R) / kT;



	float omega_motor_L = (v_L_m / r) * reduction_ratio;

	float omega_motor_R = (v_R_m / r) * reduction_ratio;



	float V_emf_L = kE * omega_motor_L;

	float V_emf_R = kE * omega_motor_R;



	// 4. デューティ比の計算 (出力 = 電圧 / バッテリー電圧)

	ff_duty_ratio_L = (V_torque_L + V_emf_L) / V_bat;

	ff_duty_ratio_R = (V_torque_R + V_emf_R) / V_bat;



	// 5. 静止摩擦補償 (速度の向きに合わせてゲタを履かせる)

	if (v_L_mm > 5.0f) ff_duty_ratio_L += Ks;

	else if (v_L_mm < -5.0f) ff_duty_ratio_L -= Ks;



	if (v_R_mm > 5.0f) ff_duty_ratio_R += Ks;

	else if (v_R_mm < -5.0f) ff_duty_ratio_R -= Ks;

}

void motor_daikei(float v_sta, float v_max, float v_end, float acc, float X) {

	  Measure_Gv_R_sum=0;
	  Measure_Gv_L_sum=0;
	if(v_sta>= v_max){
		 v_max= v_sta;
	}
	if(v_end>= v_max){
		v_end =v_max ;
	}
	PID_turn_flag=1;
	PID_flag=1;
    // 各フェーズの時間と距離を計算
    float time_st = (v_max - v_sta) / acc;
    float time_end = (v_max - v_end) / acc;

    // 加速区間の移動距離
    float accel_dist = ((v_max + v_sta) * time_st) / 2;
    // 減速区間の移動距離
    float decel_dist = ((v_max + v_end) * time_end) / 2;
    // 等速区間の移動距離
    float const_dist = X - accel_dist - decel_dist;

    // 台形制御の条件を満たしているかチェック
    if (const_dist < 0) {
        // 等速区間が無い場合（すべて加減速区間）
        v_max = sqrt((2 * acc * X + v_sta * v_sta + v_end * v_end) / 2);
        time_st = (v_max - v_sta) / acc;
        time_end = (v_max - v_end) / acc;
        accel_dist = ((v_max + v_sta) * time_st) / 2;
        decel_dist = ((v_max + v_end) * time_end) / 2;
        const_dist = 0;
    }

    // 初期化
    //wall_con_flag=1;
    Gv = v_sta;
    Gx = 0;
    Ga = acc;

    // 加速フェーズ
    while (1) {
        Ga = acc;
        if (Gv >= v_max) {
            Gv = v_max;
            break;
        }
/*        if(v_max<=v_sta){
        	break;
        }*/
    }

    // 等速フェーズ
    Ga = 0;
    while (1) {
        Ga = 0;
        if (Gx >= X-decel_dist) {
            Gv = v_max;
            break;
        }
    }

    // 減速フェーズ
    Ga = -acc;
    while (1) {
        if (Gv <= v_end) {
        	Ga=0;
            Gv = v_end+20;
           break;
        }/*
        if((Measure_Gv_R_sum+Measure_Gv_L_sum)>=2*X){
        	Gv = v_end;
        	break;
        }*/

        else if(Gx>=X){
                	break;
        }

    }
    Ga = 0;
   // wall_con_flag=0;
//    if(v_end==0){
//    	v_end_flag=1;
//
//    }

    Gv = v_end;
    //Gx = 0;
    Ga = 0;

}
void motor_daikei_decel(float v_sta, float v_max, float v_end, float acc, float decel_acc, float X) {
    if (v_sta >= v_max) v_max = v_sta;
    if (v_end >= v_max) v_end = v_max;

    Gv = v_sta;
    Gx = 0;
    float v_th = 3000;

    // --- 1. 加速フェーズ（減速距離も監視） ---
    while (1) {
        float needed_decel_dist = (Gv * Gv - v_end * v_end) / (2.0f * decel_acc);

        if (Gx + needed_decel_dist >= X) {
            break;
        }

        if (Gv < v_th) {
            Ga = acc;
        } else {
            Ga = acc * (v_max - Gv) / (v_max - v_th);
            if (Ga < 0.2*acc) Ga = 0.2*acc;
        }

        if (Gv >= v_max) {
            Gv = v_max;
            break;
        }
    }

    // --- 2. 等速フェーズ（減速タイミングを監視） ---
    while (1) {
        Ga = 0;
        // 【修正】ここでも decel_acc を使用
        float needed_decel_dist = (Gv * Gv - v_end * v_end) / (2.0f * decel_acc);

        if (Gx + needed_decel_dist >= X) {
            break;
        }

    }

    // --- 3. 減速フェーズ ---
    while (1) {
        // 【修正】減速には decel_acc を使用
        Ga = -decel_acc;

        if (Gv <= v_end) {
            Gv = v_end;
            Ga = 0;
            break;
        }
    }
}
void motor_daikei_chage_acc_dec(float v_sta, float v_max, float v_end, float acc_acc, float acc_dec, float X) {

    if(v_sta >= v_max) v_max = v_sta;
    if(v_end >= v_max) v_end = v_max;

    PID_turn_flag = 1;
    PID_flag = 1;

    // 各フェーズの時間と距離を計算
    float time_acc = (v_max - v_sta) / acc_acc;
    float time_dec = (v_max - v_end) / acc_dec;

    // 加速・減速区間の移動距離
    float accel_dist = ((v_max + v_sta) * time_acc) / 2.0f;
    float decel_dist = ((v_max + v_end) * time_dec) / 2.0f;

    // 等速区間の移動距離
    float const_dist = X - accel_dist - decel_dist;

    // 台形制御の条件を満たしているかチェック
    if (const_dist < 0) {
        // 等速区間が無い場合（三角形制御）の新しい最高到達速度を計算
        // 式: v_peak = sqrt((2*a_acc*a_dec*X + a_dec*v_sta^2 + a_acc*v_end^2) / (a_acc + a_dec))
        v_max = sqrtf((2.0f * acc_acc * acc_dec * X + acc_dec * v_sta * v_sta + acc_acc * v_end * v_end) / (acc_acc + acc_dec));

        time_acc = (v_max - v_sta) / acc_acc;
        time_dec = (v_max - v_end) / acc_dec;
        accel_dist = ((v_max + v_sta) * time_acc) / 2.0f;
        decel_dist = ((v_max + v_end) * time_dec) / 2.0f;
        const_dist = 0;
    }

    // --- 実行フェーズ ---
    Gv = v_sta;
    Gx = 0;

    // 1. 加速フェーズ
    Ga = acc_acc;
    while (1) {
        if (Gv >= v_max) {
            Gv = v_max;
            break;
        }
    }

    // 2. 等速フェーズ
    Ga = 0;
    while (1) {
        // 残り距離が減速に必要な距離になったら終了
        if (Gx >= X - decel_dist) {
            Gv = v_max;
            break;
        }
    }

    // 3. 減速フェーズ
    Ga = -acc_dec;
    while (1) {
        if (Gv <= v_end || Gx >= X) {
            Gv = v_end;
            break;
        }
    }

    // 終了処理
    Ga = 0;
    Gv = v_end;
}
void motor_daikei_change_acc(float v_sta, float v_max, float v_end,
                             float acc_low, float acc_high, float v_threshold,
                             float decel_acc, float X) {
    PID_turn_flag = 1;
    PID_flag = 1;

    // 初期ガード
    if (v_sta >= v_max) v_max = v_sta;
    if (v_end >= v_max) v_end = v_max;

    // 初期化
    Gv = v_sta;
    Gx = 0;
    Ga = acc_low;

    // --- 加速・定速フェーズ ---
    while (1) {
        if (failsafe_flag == 1 || motor_stop_flag == 1) break;

        float current_decel_dist = gensoku_X(decel_acc, v_end);

        if (Gx >= X - current_decel_dist) break;

        if (Gv < v_max) {
            if (Gv < v_threshold) {
                Ga = acc_low;  // 低速域
            } else {
                Ga = acc_high; // 高速域
            }
        } else {
            Gv = v_max;
            Ga = 0; // 定速走行
        }
    }

    // --- 減速フェーズ ---
    Ga = -decel_acc;
    while (1) {
        // 安全装置
        if (failsafe_flag == 1 || motor_stop_flag == 1) break;

        // 終了条件：距離に到達するか、速度が目標値以下になる
        if (Gx >= X) {
            break;
        }
    }

    // 終了処理
    Ga = 0;
    Gv = v_end;
}

float gensoku_X(float decel_acc,float V_end){
	float decel_dist = (Gv*Gv -V_end*V_end)/(2*decel_acc);
	return decel_dist;
}


void motor_daikei_back(float v_sta, float v_max, float v_end, float acc, float X) {

	if(v_sta>= v_max){
		 v_max= v_sta;
	}
	if(v_end>= v_max){
		v_end =v_max ;
	}
	PID_turn_flag=1;
	PID_flag=1;
    float time_st = (v_max - v_sta) / acc;
    float time_end = (v_max - v_end) / acc;

    // 加速区間の移動距離
    float accel_dist = ((v_max + v_sta) * time_st) / 2;
    // 減速区間の移動距離
    float decel_dist = ((v_max + v_end) * time_end) / 2;
    // 等速区間の移動距離
    float const_dist = X - accel_dist - decel_dist;

    // 台形制御の条件を満たしているかチェック
    if (const_dist < 0) {
        // 等速区間が無い場合（すべて加減速区間）
        v_max = sqrt((2 * acc * X + v_sta * v_sta + v_end * v_end) / 2);
        time_st = (v_max - v_sta) / acc;
        time_end = (v_max - v_end) / acc;
        accel_dist = ((v_max + v_sta) * time_st) / 2;
        decel_dist = ((v_max + v_end) * time_end) / 2;
        const_dist = 0;
    }

    // 初期化
    //wall_con_flag=1;
    Gv = -v_sta;
    Gx = 0;
    Ga = -acc;

    // 加速フェーズ
    while (1) {
        Ga = -acc;
        if (Gx <= -(accel_dist)) {
            Gv = -v_max;
            break;
        }
    }

    // 等速フェーズ
    Ga = 0;
    while (1) {
        Ga = 0;
        if (Gx <= -(accel_dist + const_dist)) {
            Gv = -v_max;
            break;
        }
    }

    // 減速フェーズ
    Ga = acc;
    while (1) {
        if (Gv >= -v_end) {
            Gv = -v_end;
            break;
        }
    }
    Ga = 0;
   // wall_con_flag=0;
    if(v_end==0){
    	v_end_flag=1;

    }
    //Log_flag=0;

    //wall_con_flag=1;
    Gv = -v_end;
    //Gx = 0;
    Ga = 0;
    //v_end_flag=1;
    Gdegree=0;

}

void omega_daikei_L(float v_sta, float v_max, float v_end, float acc, float Daikei_degree) {
	v_end_flag=1;
	wall_conf_flag=0;
   // PID_gyro_reset_flag=1;
	PID_turn_flag=2;
	PID_flag=2;
    Measure_degree=0;
	float X =  Daikei_degree;

    float time_st = (v_max - v_sta) / acc;
    float time_end = (v_max - v_end) / acc;

    // 加速区間の移動距離
    float accel_dist = ((v_max + v_sta) * time_st) / 2;
    // 減速区間の移動距離
    float decel_dist = ((v_max + v_end) * time_end) / 2;
    // 等速区間の移動距離
    float const_dist = X - accel_dist - decel_dist;

    // 台形制御の条件を満たしているかチェック
    if (const_dist < 0) {
        // 等速区間が無い場合（すべて加減速区間）
        v_max = sqrt((2 * acc * X + v_sta * v_sta + v_end * v_end) / 2);
        time_st = (v_max - v_sta) / acc;
        time_end = (v_max - v_end) / acc;
        accel_dist = ((v_max + v_sta) * time_st) / 2;
        decel_dist = ((v_max + v_end) * time_end) / 2;
        const_dist = 0;

    }

    // 初期化
    //wall_con_flag=1;
    Gomega = v_sta;
    Gdegree=0;

    Gomega_acc = acc;
    omega_end_flag=1;
    // 加速フェーズ
    while (1) {
        Gomega_acc = acc;
        if (Gomega >= v_max) {
            Gomega = v_max;
            break;
        }
    }

    // 等速フェーズ
    Gomega_acc = 0;
    while (1) {
    	Gomega_acc = 0;
        if (Gdegree>= X-decel_dist) {
        	Gomega = v_max;
            break;
        }
    }

    Gomega_acc = -acc;
    while (1) {
/*    	 if (Gomega <= v_end) {
    	        	Gomega_acc =0;
    	        	Gomega =v_end;
    	            break;
    	 }*/
/*        if (Gomega <= v_end+100) {
        	Gomega_acc =0;
        	Gomega =v_end+100;
            //break;
        }*/
        if (Gomega <= v_end) {
        	Gomega_acc =0;
        	Gomega =v_end;
        	break;
        }else if(Measure_degree>=Daikei_degree*0.98){
        	Gomega_acc =0;
        	Gomega =v_end;
        	break;
        }
        if (failsafe_flag == 1) {
            break;
        }
    }
    Gomega_acc = 0;
   // wall_con_flag=0;
    if(v_end==0){
    	omega_end_flag=1;

    }
    //PID_gyro_reset_flag=1;
    Gomega = v_end;

    Gomega_acc = 0;
    Gdegree=0;
    Measure_degree=0;
    PID_flag=1;
	PID_turn_flag=1;
}


void senkai_omega_daikei_L(float v_sta, float v_max, float v_end, float acc, float Daikei_degree) {
	v_end_flag=1;
	wall_conf_flag=0;
	PID_flag=3;
	PID_turn_flag=3;
    Measure_degree=0;
	float X =  TreadWidth*2000*M_PI*Daikei_degree /360;
   // Log_flag=1;
    // 各フェーズの時間と距離を計算
    float time_st = (v_max - v_sta) / acc;
    float time_end = (v_max - v_end) / acc;

    // 加速区間の移動距離
    float accel_dist = ((v_max + v_sta) * time_st) / 2;
    // 減速区間の移動距離
    float decel_dist = ((v_max + v_end) * time_end) / 2;
    // 等速区間の移動距離
    float const_dist = X - accel_dist - decel_dist;

    // 台形制御の条件を満たしているかチェック
    if (const_dist < 0) {
        // 等速区間が無い場合（すべて加減速区間）
        v_max = sqrt((2 * acc * X + v_sta * v_sta + v_end * v_end) / 2);
        time_st = (v_max - v_sta) / acc;
        time_end = (v_max - v_end) / acc;
        accel_dist = ((v_max + v_sta) * time_st) / 2;
        decel_dist = ((v_max + v_end) * time_end) / 2;
        const_dist = 0;
    }

    // 初期化
    //wall_con_flag=1;
    Gomega = v_sta;
    Gdegree=0;
    Gomega_acc = acc;
    omega_end_flag=1;
    // 加速フェーズ
    while (1) {
        Gomega_acc = acc;
        if (Gomega >= v_max) {
            Gomega = v_max;
            break;
        }
    }

    // 等速フェーズ
    Gomega_acc = 0;
    while (1) {
    	Gomega_acc = 0;
        if (Gdegree>= 360*(accel_dist + const_dist)/(TreadWidth*2000*M_PI)) {
        	Gomega = v_max;
            break;
        }
    }

    // 減速フェーズ
    Gomega_acc = -acc;
    while (1) {
        if (Gomega <= v_end) {
        	Gomega = 10;
            break;
        }else if(Measure_degree>=Daikei_degree){
        	break;
        }
        if (failsafe_flag == 1) {
            break;
        }
    }
    Gomega = v_end;
    Gomega_acc = 0;
   // wall_con_flag=0;
    if(v_end==0){
    	omega_end_flag=1;

    }
    //Log_flag=0;

    //wall_con_flag=1;
    Gomega = v_end;
    //Gx = 0;
    Gomega_acc = 0;
    Gdegree=0;
    Measure_degree=0;
    senkai_flag=0;
    //motor_stop_flag=0;
	PID_turn_flag=1;
}



void omega_daikei_R(float v_sta, float v_max, float v_end, float acc, float Daikei_degree) {
	v_end_flag=1;
	wall_conf_flag=0;
   // PID_gyro_reset_flag=1;
	PID_turn_flag=2;
	PID_flag=2;
    Measure_degree=0;
	float X = Daikei_degree ;
   // Log_flag=1;
    // 各フェーズの時間と距離を計算
    float time_st = (v_max - v_sta) / acc;
    float time_end = (v_max - v_end) / acc;

    // 加速区間の移動距離
    float accel_dist = ((v_max + v_sta) * time_st) / 2;
    // 減速区間の移動距離
    float decel_dist = ((v_max + v_end) * time_end) / 2;
    // 等速区間の移動距離
    float const_dist = X - accel_dist - decel_dist;

    // 台形制御の条件を満たしているかチェック
    if (const_dist < 0) {
        // 等速区間が無い場合（すべて加減速区間）
        v_max = sqrt((2 * acc * X + v_sta * v_sta + v_end * v_end) / 2);
        time_st = (v_max - v_sta) / acc;
        time_end = (v_max - v_end) / acc;
        accel_dist = ((v_max + v_sta) * time_st) / 2;
        decel_dist = ((v_max + v_end) * time_end) / 2;
        const_dist = 0;
    }

    // 初期化
    //wall_con_flag=1;
    Gomega = -v_sta;
    Gdegree=0;

    Gomega_acc = -acc;
    omega_end_flag=1;
    // 加速フェーズ
    while (1) {
        Gomega_acc = -acc;
        if (Gomega <= -v_max) {
            Gomega = -v_max;
            break;
        }
    }

    // 等速フェーズ
    Gomega_acc = 0;
    while (1) {
    	Gomega_acc = 0;
        if (Gdegree<= -X+decel_dist) {
        	Gomega = -v_max;
            break;
        }
    }

    // 減速フェーズ
    Gomega_acc = acc;

    while (1) {
/*    	 if (Gomega >= -v_end) {
    	        	Gomega_acc =0;
    	        	Gomega =v_end;
    	            break;
    	        }
        if (Gomega >= -v_end-100) {
        	Gomega_acc =0;
        	Gomega =-v_end-100;
           //break;
        }*/
        if (Gomega >= -v_end) {
        	Gomega_acc =0;
        	Gomega =-v_end;
        	break;
        }else if(Measure_degree<=-Daikei_degree*0.98){
            Gomega_acc = 0;
            Gomega = -v_end;
        	break;
        }
        if (failsafe_flag == 1) {
            break;
        }
    }
    Gomega_acc = 0;
   // wall_con_flag=0;
    if(v_end==0){
    	omega_end_flag=1;

    }
    //PID_gyro_reset_flag=1;
    Gomega = -v_end;

    Gomega_acc = 0;
    Gdegree=0;
    Measure_degree=0;
    PID_flag=1;
	PID_turn_flag=1;
}



void senkai_omega_daikei_R(float v_sta, float v_max, float v_end, float acc, float Daikei_degree) {
	v_end_flag=1;
	wall_conf_flag=0;
	PID_flag=3;
	PID_turn_flag=3;
    Measure_degree=0;
	float X =  TreadWidth*2000*M_PI*Daikei_degree /360;
   // Log_flag=1;
    // 各フェーズの時間と距離を計算
    float time_st = (v_max - v_sta) / acc;
    float time_end = (v_max - v_end) / acc;

    // 加速区間の移動距離
    float accel_dist = ((v_max + v_sta) * time_st) / 2;
    // 減速区間の移動距離
    float decel_dist = ((v_max + v_end) * time_end) / 2;
    // 等速区間の移動距離
    float const_dist = X - accel_dist - decel_dist;

    // 台形制御の条件を満たしているかチェック
    if (const_dist < 0) {
        // 等速区間が無い場合（すべて加減速区間）
        v_max = sqrt((2 * acc * X + v_sta * v_sta + v_end * v_end) / 2);
        time_st = (v_max - v_sta) / acc;
        time_end = (v_max - v_end) / acc;
        accel_dist = ((v_max + v_sta) * time_st) / 2;
        decel_dist = ((v_max + v_end) * time_end) / 2;
        const_dist = 0;
    }

    // 初期化
    //wall_con_flag=1;
    Gomega = -v_sta;
    Gdegree=0;
    Gomega_acc = -acc;
    omega_end_flag=1;
    // 加速フェーズ
    while (1) {
        Gomega_acc = -acc;
        if (Gomega <= -v_max) {
            Gomega = -v_max;
            break;
        }
    }

    // 等速フェーズ
    Gomega_acc = 0;
    while (1) {
    	Gomega_acc = 0;
        if (Gdegree<= -360*(accel_dist + const_dist)/(TreadWidth*2000*M_PI)) {
        	Gomega = -v_max;
            break;
        }
    }

    // 減速フェーズ
    Gomega_acc = acc;
    while (1) {
        if (Gomega >= v_end) {
        	Gomega = -10;
            break;
        }else if(Measure_degree<=-Daikei_degree){
        	break;
        }
        if (failsafe_flag == 1) {
            break;
        }
    }
    Gomega_acc = 0;
   // wall_con_flag=0;
    if(v_end==0){
    	omega_end_flag=1;

    }

    Gomega = -v_end;
    Gomega_acc = 0;
    Gdegree=0;
    Measure_degree=0;
    senkai_flag=0;
	PID_turn_flag=1;
}



void motor_linear_accel_decel(float target_Gv, float acc, float X) {
    // 走行距離計測の初期化 (現在の位置からの相対距離を測るため0クリア)
    Gx = 0;

    // 1. 加速か減速かの判定
    if (Gv < target_Gv) {
        // --- 加速フェーズ ---
        Ga = acc;
        while (1) {
            // 割り込み側で Gv が目標に達するか、距離を走りきったら抜ける
            if (Gv >= target_Gv) {
                Gv = target_Gv;
                break;
            }
            if (Gx >= X) {
                break;
            }
        }
    } else if (Gv > target_Gv) {
        // --- 減速フェーズ ---
        Ga = -acc;
        while (1) {
            if (Gv <= target_Gv) {
                Gv = target_Gv;
                break;
            }
            if (Gx >= X) {
                break;
            }
        }
    }

    // 2. 残り距離の等速フェーズ (もし目標速度に達しても距離 X に満たない場合)
    Ga = 0;
    Gv = target_Gv; // 速度を固定
    while (1) {
        if (Gx >= X) {
            break;
        }
    }

    // フェーズ終了時の安全処理
    Ga = 0;
}

void calculate_duty_ratio(float v_L, float v_R, float acc_L, float acc_R) {

    // 左右のトルク計算
    float T_L = m * Tire_dia / 2.0f * acc_L / (2.0f  * reduction_ratio);
    float T_R = m * Tire_dia / 2.0f * acc_R / (2.0f  * reduction_ratio);

    // 目標角速度の計算（rad/ms）
    float Target_omega_L = 60.0f * v_L / 1000.0f * reduction_ratio / (M_PI * Tire_dia);
    float Target_omega_R = 60.0f * v_R / 1000.0f * reduction_ratio / (M_PI * Tire_dia);

/*    // PID制御による角速度補正
    float PID_omega_L = calculate_PID_omega_L(Target_omega_L);
    float PID_omega_R = calculate_PID_omega_R(Target_omega_R);*/

    // バックEMFの計算
    float E_L = kE * (Target_omega_L);// + PID_omega_L);
    float E_R = kE * (Target_omega_R);// + PID_omega_R);



    // デューティ比の計算 (グローバル変数に代入)
    duty_ratio_L = ((T_L * R / kT) + E_L) / V_bat;
    duty_ratio_R = ((T_R * R / kT) + E_R) / V_bat;

    // デューティ比の制限
    if (duty_ratio_L > 0.99f) {
        duty_ratio_L = 0.99f;
    }
    if (duty_ratio_R > 0.99f) {
        duty_ratio_R = 0.99f;
    }
    if (duty_ratio_L < -0.99f) {
        duty_ratio_L = -0.99f;
    }
    if (duty_ratio_R < -0.99f) {
        duty_ratio_R = -0.99f;
    }
}

void failsafe(){
	if(failsafe_flag==1){
		LED_All_On();
	}
}

int check_lifted_condition(float accel_y, float gyro_z) {
    static uint16_t lifted_counter = 0;
    const uint16_t THRESHOLD_TIME = 50;

    if (fabs(accel_y) > 50.0f ){//|| fabs(gyro_z) > 10.0f) {
        lifted_counter++;
    } else {
        if (lifted_counter > 0) lifted_counter--;
    }

    if (lifted_counter > THRESHOLD_TIME) {
    	log_data_2(3,(Measure_Gv_R+ Measure_Gv_L)*1000 / 2.0f);
        return 1;
    }
    return 0;
}

// 角度偏差によるフェールセーフ判定関数
int check_angle_error_condition(float target_degree, float current_degree) {
    static uint16_t error_counter = 0;
    const uint16_t ERROR_THRESHOLD_TIME = 100; // 50ms（ループ周期が1msの場合）
    const float MAX_ALLOWABLE_ERROR = 50.0f;    // 許容できる最大誤差（30度）

    float angle_error = fabs(target_degree - current_degree);

    if (angle_error > MAX_ALLOWABLE_ERROR) {
        error_counter++;
    } else {
        if (error_counter > 0) error_counter--;
    }

    if (error_counter > ERROR_THRESHOLD_TIME) {
    	log_data_2(2,(Measure_Gv_R+ Measure_Gv_L)*1000 / 2.0f);
        return 1; // 異常あり
    }
    return 0; // 正常
}

// 速度偏差によるフェールセーフ判定関数
int check_velocity_error_condition(float theory_v, float meas_v_r, float meas_v_l) {
    static uint16_t v_error_counter = 0;
    const uint16_t V_ERROR_THRESHOLD_TIME = 100; // 150ms（環境に合わせて調整）
    const float MAX_V_DIFF = 500.0f;             // 許容できる最大速度差（単位に合わせて調整）

    // 実測速度の平均を算出
    float measured_v_avg = (meas_v_r + meas_v_l) * 1000.0f / 2.0f;

    // 理論速度と実測速度の差の絶対値を計算
    float velocity_diff = fabs(theory_v - measured_v_avg);

    if (velocity_diff > MAX_V_DIFF) {
        v_error_counter++;
    } else {
        if (v_error_counter > 0) v_error_counter--;
    }

    if (v_error_counter > V_ERROR_THRESHOLD_TIME) {
    	log_data_2(1,(Measure_Gv_R+ Measure_Gv_L)*1000 / 2.0f);
        return 1; // 速度異常（スリップまたはスタック）
    }
    return 0;
}

int tim_count = 0;
int timer_flag = 0;

void timer_count() {
    // すでにタイマーが終了している場合は何もしない
    if (timer_flag == 1) {
        return;
    }

    // 180,000ms (3分) に達したらフラグを立てる
    if (tim_count >= 180000) {
        timer_flag = 1;
    } else {
        tim_count++; // スペルミスを修正 (tim_coun -> tim_count)
    }
}
