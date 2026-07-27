/*
 * adati.c
 *
 *  Created on: Nov 27, 2024
 *      Author: lingm
 */
#include "stdio.h"
#include <stdlib.h>

#include "usart.h"
#include "adati.h"
#include "move.h"
#include "MOTOR.h"
#include "wall.h"
#include "PL_sensor.h"
#include "PL_timer.h"
#include "PID.h"
#include "log.h"
#include "SPEAKER.h"
#include "define.h"

#include "saitan.h"


#define adati_cost 1

// 壁情報
uint32_t wall_X[Map_Size + 2] = {0}; // 水平方向の壁データ
uint32_t wall_Y[Map_Size + 2] = {0}; // 垂直方向の壁データ
uint32_t wall_log_X[Map_Size +2] = {0}; // 水平方向の壁データ
uint32_t wall_log_Y[Map_Size + 2] = {0}; // 垂直方向の壁データ

// 畳み込みコスト
uint16_t adati_num[Map_Size+2][Map_Size+2] = {0};

uint16_t adati_move_log[Map_Size+2][Map_Size+2] = {0};
//int math_X, math_Y;

// キュー関連
uint16_t QUEUE_X[2000];
uint16_t QUEUE_Y[2000];
uint16_t QUEUE_head = 0;
uint16_t QUEUE_tail = 0;

uint16_t Player_X = 0;
uint16_t Player_Y = 0;
uint16_t Player_D = 90;

uint16_t GOAL_X = 7;//hidariue
uint16_t GOAL_Y = 8;
uint16_t START_X=0;
uint16_t START_Y=0;

#define HISTORY_MAX 256  // 履歴バッファの最大数（リングバッファ用）

// 1マス分・1箇所の壁の書き換え情報
typedef struct {
    int x;            // X座標（またはY座標）
    uint16_t mask;    // 変更した壁のビットマスク（例: 0x01, 0x02 など）
    uint8_t is_X;     // 1: wall_X の変更, 0: wall_Y の変更
} WallUpdate;

// 1ステップ（1回の移動・壁取得）で更新された壁のセット
typedef struct {
    WallUpdate updates[4]; // 1つのマスで最大4方向の壁が新しく見つかる可能性があるため
    int count;             // このステップで記録した壁の数
} WallStep;

// グローバル変数
WallStep undo_buffer[HISTORY_MAX];
int history_head = 0;   // 次に書き込むインデックス
int history_count = 0;  // 現在保存されている履歴数



uint16_t math_GOAL_X = 0;
uint16_t math_GOAL_Y = 3;

int adati_pass[258];
uint16_t adati_pass_count;

int slalom_flag=0;

uint8_t mode_adati = 1;
uint8_t count =0;

int zenmen_math_GOAL_X[256 * 4]; // 256*4以上
int zenmen_math_GOAL_Y[256 * 4];
int zenmen_math_GOAL_count;
int pass[256];
int pass_count = 0;

float gain=0.7;

void change_goal(){
	GOAL_X =7;
	GOAL_Y = 8;
	pritn_GOAL();
}


// 16x16の迷路用の訪問記録配列 (0: 未訪問, 1: 訪問済み)
uint8_t visited[16][16] = {0};

// 訪問記録をすべて未訪問(0)にリセットする関数
void clear_visited_map(void) {
    for (int x = 0; x < 16; x++) {
        for (int y = 0; y < 16; y++) {
            visited[x][y] = 0;
        }
    }
}
float tansaku_Gv =600;
int adati_maekabe_Wall_Threshold[4]  ={50, 70, 70, 50};
// = {500,300, 80, 120,0}; // 各センサの連続検知回数を記録[5] = {300,300, 80, 100,0}; // 各センサの連続検知回数を記録
//int adati_Wall_Threshold[5] = {100,400, 200, 100,0}; // 各センサの連続検知回数を記録
int adati_Wall_Threshold[5] = {30,120, 70, 30,40}; // 各センサの連続検知回数を記
void pritn_GOAL(){
	printf("GOAL_X:%d,Y:%d",GOAL_X,GOAL_Y);
}


void wall_get(){

	if(Player_D==90){
		if(g_sensor[0][0]>= adati_Wall_Threshold[0]&&g_sensor[3][0]>= adati_Wall_Threshold[3]){
			wall_X[Player_X] |=(1<<(Player_Y+1));
			maekabe_flag=1;
		}else{
			maekabe_flag=0;
		}

		if(g_sensor[1][0]>= adati_Wall_Threshold[1]){
			wall_Y[Player_Y] |=(1<<(Player_X+1));
		}

		if(g_sensor[2][0]>= adati_Wall_Threshold[2]){
			wall_Y[Player_Y] |=(1<<Player_X);

		}

		wall_log_X[Player_X] |=(1<<(Player_Y+1));
		wall_log_Y[Player_Y] |=(1<<(Player_X+1));
		wall_log_Y[Player_Y] |=(1<<Player_X);

	}else if(Player_D==270){
		//if((g_sensor[0]>= adati_Wall_Threshold[0])&&(g_sensor[3]>= adati_Wall_Threshold[3])){
		if(g_sensor[0][0]>= adati_Wall_Threshold[0]&&g_sensor[3][0]>= adati_Wall_Threshold[3]){
			wall_X[Player_X] |=(1<<Player_Y);
		maekabe_flag=1;
	}else{
		maekabe_flag=0;
	}

		if(g_sensor[1][0]>= adati_Wall_Threshold[1]){
			wall_Y[Player_Y] |=(1<<Player_X);
		}

		if(g_sensor[2][0]>= adati_Wall_Threshold[2]){
			wall_Y[Player_Y] |=(1<<(Player_X+1));
		}

		wall_log_X[Player_X] |=(1<<Player_Y);
		wall_log_Y[Player_Y] |=(1<<Player_X);
		wall_log_Y[Player_Y] |=(1<<(Player_X+1));

	}else if(Player_D==0){
		if(g_sensor[0][0]>= adati_Wall_Threshold[0]&&g_sensor[3][0]>= adati_Wall_Threshold[3]){
			wall_Y[Player_Y] |=(1<<(Player_X+1));
		maekabe_flag=1;
	}else{
		maekabe_flag=0;
	}

		if(g_sensor[1][0]>= adati_Wall_Threshold[1]){
			wall_X[Player_X] |=(1<<Player_Y);

		}

		if(g_sensor[2][0]>= adati_Wall_Threshold[2]){
			wall_X[Player_X] |=(1<<(Player_Y+1));
		}

		wall_log_Y[Player_Y] |=(1<<(Player_X+1));
		wall_log_X[Player_X] |=(1<<Player_Y);
		wall_log_X[Player_X] |=(1<<(Player_Y+1));

	}else if(Player_D==180){
		if(g_sensor[0][0]>= adati_Wall_Threshold[0]&&g_sensor[3][0]>= adati_Wall_Threshold[3]){
			wall_Y[Player_Y] |=(1<<Player_X);
			maekabe_flag=1;
					}else{
						maekabe_flag=0;
					}

		if(g_sensor[1][0]>= adati_Wall_Threshold[1]){
			wall_X[Player_X] |=(1<<(Player_Y+1));
		}

		if(g_sensor[2][0]>= adati_Wall_Threshold[2]){
			wall_X[Player_X] |=(1<<Player_Y);
		}

		wall_log_Y[Player_Y] |=(1<<Player_X);
		wall_log_X[Player_X] |=(1<<(Player_Y+1));
		wall_log_X[Player_X] |=(1<<Player_Y);
	}
}


void add_to_history() {
	 if(adati_num[math_GOAL_X][math_GOAL_Y]==999){
		 adati_move_log[math_GOAL_X][math_GOAL_Y] = 1;
	}
   	 if(adati_num[Player_X][Player_Y]==999){//GOALgahusagaereteiru
   		 adati_move_log[math_GOAL_X][math_GOAL_Y] = 1;
   	 }
   	 if(adati_num[0][1]==999){//GOALgahusagaereteiru
   		 adati_move_log[math_GOAL_X][math_GOAL_Y] = 1;
   	 }


	adati_move_log[Player_X][Player_Y] = 1;
}


void add_tansakuhuka_to_history() {
    for (int x = 0; x < Map_Size; x++) {
        for (int y = 0; y < Map_Size; y++) {

          	 if(adati_num[x][y]==999){//GOALgahusagaereteiru
          		 adati_move_log[x][y] = 1;
          	 }

        }
    }
	adati_move_log[Player_X][Player_Y] = 1;
}
void not_history(){
    int min_distance = 999;
    int target_x = -1;
    int target_y = -1;

    // 16x16 の迷路内（インデックス 0 〜 Map_Size-1）を探索
    for (int x = 0; x < Map_Size; x++) {
        for (int y = 0; y < Map_Size; y++) {

            // まだ訪問していないマス（0）を対象にする
            if (adati_move_log[x][y] == 0) {

                // 現在の自己座標 (Player_X, Player_Y) からの距離（マンハッタン距離）を計算
                int dist = abs(x - Player_X) + abs(y - Player_Y);

                // より近い未訪問マスが見つかったら更新
                if (dist < min_distance) {
                    min_distance = dist;
                    target_x = x;
                    target_y = y;
                }
            }

        }
    }

    // ① 近場に未訪問マスが見つかった場合、そこを次のゴールにする
    if (target_x != -1 && target_y != -1) {
        math_GOAL_X = target_x;
        math_GOAL_Y = target_y;
        return;
    }

/*    // ② 【すべて訪問済みの場合】adati_numが0の地点（スタート）を最終目的地にして帰らせる
    for (int x = 0; x < Map_Size; x++) {
        for (int y = 0; y < Map_Size; y++) {
            if (adati_num[x][y] == 0) {
                math_GOAL_X = x;
                math_GOAL_Y = y;
                return;
            }
        }
    }*/
}


// adati.h 側の記述を以下のように修正
void add_to_log_history(int x, int y, uint16_t new_wall_mask) {
/*    // 1. リングバッファの現在の書き込み位置を取得
    WallStep *step = &undo_buffer[history_head];
    step->count = 0; // カウントを初期化

    // 例: X方向の壁で、まだ記録されていない（wall_log_Xが立っていない）壁があれば履歴に追加
    // ※以下は実装例です。お使いの壁データ構造に合わせてビット判定を調整してください。

     X方向の壁チェック例
    uint16_t diff_X = new_wall_mask & ~wall_log_X[x]; // 未記録の壁だけ抽出
    if (diff_X != 0) {
        if (step->count < 20) {
            step->updates[step->count].x = x;
            step->updates[step->count].mask = diff_X;
            step->updates[step->count].is_X = 1;
            step->count++;
        }
    }

     Y方向の壁チェック例
    uint16_t diff_Y = new_wall_mask & ~wall_log_Y[y]; // 未記録の壁だけ抽出
    if (diff_Y != 0) {
        if (step->count < 20) {
            step->updates[step->count].x = y; // Yのインデックスを格納
            step->updates[step->count].mask = diff_Y;
            step->updates[step->count].is_X = 0;
            step->count++;
        }
    }

    // 2. 履歴ポインタと件数を更新（リングバッファ）
    history_head = (history_head + 1) % HISTORY_MAX;
    if (history_count < HISTORY_MAX) {
        history_count++;
    }*/
}
void delete_last_5_logs() {
/*    int delete_count = (history_count < 20) ? history_count : 20;

    for (int k = 0; k < delete_count; k++) {
        // 直近のインデックスから順に遡る
        history_head = (history_head - 1 + HISTORY_MAX) % HISTORY_MAX;
        WallStep *step = &undo_buffer[history_head];

        for (int j = 0; j < step->count; j++) {
            WallUpdate *u = &step->updates[j];
            if (u->is_X) {
                wall_X[u->x] &= ~(u->mask);     // 壁情報のクリア
                wall_log_X[u->x] &= ~(u->mask); // 既知フラグのクリア
            } else {
                wall_Y[u->x] &= ~(u->mask);     // u->y を u->x に変更
                wall_log_Y[u->x] &= ~(u->mask); // u->y を u->x に変更
            }
        }
        step->count = 0; // ステップをリセット
        history_count--;
    }*/
}

void adati_create_pass(){

	for(int i=0;i<=16;i++){
		for(int j=0;j<=16;j++){
			if(!(wall_log_Y[j] & (1 << i))){
				wall_Y[j] |=(1<<i);
			}
			if(!(wall_log_X[j] & (1 << i))){
				wall_X[j] |=(1<<i);
			}

		}
	}

	for(int i=0;i<=Map_Size;i++){
		wall_X[i] |=(1<<0);
		wall_X[i] |=(1<<16);
		wall_Y[i] |=(1<<0);
		wall_Y[i] |=(1<<16);
	}

	wall_Y[0] |=(1<<1);
	 math_GOAL_X = GOAL_X;
	 math_GOAL_Y = GOAL_Y;
	Calculate_adati_math();
	print_adatimap();

	int pass_X=0,pass_Y=1,pass_D=90;
	adati_pass[0]=2;
	adati_pass_count=1;
	scanf_adati_pass(2, 0);
	int MAX = 0;
	int pass_num ;
	for(int i =0;i<256;i++){
		MAX = 0;
		pass_num =0;

		MAX = adati_num[pass_X][pass_Y];
		if(pass_D==90){
			if(adati_num[pass_X][pass_Y+1]<MAX
					&&(!(wall_X[pass_X] & (1 << (pass_Y+1))))){
				MAX = adati_num[pass_X][pass_Y+1];
				pass_num = 2;
			}
			if(adati_num[pass_X+1][pass_Y]<MAX
					&&(!(wall_Y[pass_Y] & (1 << (pass_X+1))))){
				MAX =adati_num[pass_X+1][pass_Y];
				pass_num = 45;
			}
			if(adati_num[pass_X-1][pass_Y]<MAX
					&&(!(wall_Y[pass_Y] & (1 << (pass_X))))){
				MAX = adati_num[pass_X-1][pass_Y];
				pass_num = -45;
			}
			if(adati_num[pass_X][pass_Y-1]<MAX
					&&(!(wall_X[pass_X] & (1 << pass_Y)))){
				MAX = adati_num[pass_X][pass_Y-1];
				pass_num = -2;
			}
		}
		else if(pass_D==270){
			if(adati_num[pass_X][pass_Y-1]<MAX
					&&(!(wall_X[pass_X] & (1 << pass_Y)))){
				MAX = adati_num[pass_X][pass_Y-1];
				pass_num  = 2;
			}
			if(adati_num[pass_X-1][pass_Y]<MAX
					&&(!(wall_Y[pass_Y] & (1 << pass_X)))){
				MAX =adati_num[pass_X-1][pass_Y];
				pass_num  = 45;
			}
			if(adati_num[pass_X+1][pass_Y]<MAX
					&&(!(wall_Y[pass_Y] & (1 << (pass_X+1))))){
				MAX = adati_num[pass_X+1][pass_Y];
				pass_num = -45;
			}
			if(adati_num[pass_X][pass_Y+1]<MAX
					&&(!(wall_X[pass_X] & (1 << (pass_Y+1))))){
				MAX = adati_num[pass_X][pass_Y+1];
				pass_num = -2;
			}
		}

		else if(pass_D==0){
			if(adati_num[pass_X+1][pass_Y]<MAX
					&&(!(wall_Y[pass_Y] & (1 << (pass_X+1))))){
				MAX = adati_num[pass_X+1][pass_Y];
				pass_num  = 2;
			}
			if(adati_num[pass_X][pass_Y-1]<MAX
					&&(!(wall_X[pass_X] & (1 << pass_Y)))){
				MAX = adati_num[pass_X][pass_Y-1];
				pass_num  = 45;
			}
			if(adati_num[pass_X][pass_Y+1]<MAX
					&&(!(wall_X[pass_X] & (1 << (pass_Y+1))))){
				MAX = adati_num[pass_X][pass_Y+1];
				pass_num  = -45;
			}
			if(adati_num[pass_X-1][pass_Y]<MAX
					&&(!(wall_Y[pass_Y] & (1 << pass_X)))){
				MAX = adati_num[pass_X-1][pass_Y];
				pass_num  = -2;
			}
		}
		else if(pass_D==180){
			if(adati_num[pass_X-1][pass_Y]<MAX
					&&
					(!(wall_Y[pass_Y] & (1 << pass_X)))){
				MAX = adati_num[pass_X-1][pass_Y];
				pass_num = 2;
			}
			if(adati_num[pass_X][pass_Y+1]<MAX
					&&(!(wall_X[pass_X] & (1 << (pass_Y+1))))){
				MAX = adati_num[pass_X][pass_Y+1];
				pass_num  = 45;
			}
			if(adati_num[pass_X][pass_Y-1]<MAX
					&&(!(wall_X[pass_X] & (1 << pass_Y)))){
				MAX = adati_num[pass_X][pass_Y-1];
				pass_num  = -45;
			}
			if(adati_num[pass_X+1][pass_Y]<MAX
					&&(!(wall_Y[pass_Y] & (1 << (pass_X+1))))){
				MAX = adati_num[pass_X+1][pass_Y];
				pass_num = -2;
			}
		}

		adati_pass[adati_pass_count]= pass_num;
		scanf_adati_pass(pass_num, adati_pass_count);
		adati_pass_count++;


		if(	pass_num ==2){
				if(pass_D==90){
					pass_Y++;
				}
				else if(pass_D==270){
					pass_Y--;
				}
				else if(pass_D==0){
					pass_X++;
				}
				else if(pass_D==180){
					pass_X--;
				}

		}
		else if(pass_num ==45){
				if(pass_D==90){
					pass_X++;
					pass_D=0;
				}
				else if(pass_D==270){
					pass_X--;
					pass_D=180;
				}
				else if(pass_D==0){
					//Player_X++;
					pass_Y--;
					pass_D=270;
				}
				else if(pass_D==180){
					//Player_X--;
					pass_Y++;
					pass_D=90;
				}
		}
		else if(pass_num==-45){
				if(pass_D==90){
					pass_X--;
					pass_D=180;
				}
				else if(pass_D==270){
					pass_X++;
					pass_D=0;
				}
				else if(pass_D==0){
					//Player_X--;
					pass_Y++;
					pass_D=90;
				}
				else if(pass_D==180){
					//Player_X++;
					pass_Y--;
					pass_D=270;
				}
		}
		else if(pass_num ==-2){
				if(pass_D==90){
					pass_Y--;
					pass_D=270;
				}
				else if(pass_D==270){
					pass_Y++;
					pass_D=90;
				}
				else if(pass_D==0){
					pass_X--;
					pass_D=180;
				}
				else if(pass_D==180){
					pass_X++;
					pass_D=0;
				}
		}

		if(pass_X== GOAL_X &&pass_Y==GOAL_Y)
		{
			//move_stop_300(180);
			printf("GOAL");
			break;
		}
	}
	adati_pass[adati_pass_count]= 1;
	scanf_adati_pass(1, adati_pass_count+1);
}


void adati_move( uint8_t mode ){
	for(int i=0;i<=Map_Size;i++){
		wall_X[i] |=(1<<0);
		wall_X[i] |=(1<<16);
		wall_Y[i] |=(1<<0);
		//wall_Y[i] |=(1<<2);
		wall_Y[i] |=(1<<16);
	}
	wall_Y[0] |=(1<<1);
	 math_GOAL_X = GOAL_X;
	 math_GOAL_Y = GOAL_Y;
	 Player_X = START_X;
	 Player_Y = START_Y;
	 Player_D = 90;

	 if(mode ==1 ){
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }else if(mode ==2){
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }else if(mode ==3){
			FUN_PWM_Setup();
	        FUN_PID_flag=1;
	        FUN_MOTOR_flag = 3;
	        wait_ms(1000);
		 tansaku_Gv =tansaku_Gv_1000;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,10000,80);
	 }else{
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }


	 slalom_flag=0;
	 Player_Y++;

	 wall_get_flag=0;
	 Gx=0;
	 int count=0;
	 for(int move_count= 0;move_count<=1000;move_count++){
		 Gx=0;
		 add_to_history();
		 wall_conf_flag=1;
		wall_get();

		if(timer_flag==1){
			math_GOAL_X = START_X;
			math_GOAL_Y = START_Y;
		}
		else if(Player_X==math_GOAL_X&&Player_Y==math_GOAL_Y){
			 not_history();
				//add_tansakuhuka_to_history();
			 if(mode ==2 )break;
				 //break;
//			 math_GOAL_X = START_X;
//			 math_GOAL_Y = START_Y;
		}
		if(adati_num[Player_X][Player_Y]==999){
			not_history();
			if(count>=25){
				failsafe_flag=1;
	            delete_last_5_logs();
				break;
			}else if(count>=20){
				count++;
				math_GOAL_X = START_X;
				math_GOAL_Y = START_Y;
			}else{
				count++;


			}


		}

		if(Player_X==START_X&&Player_Y==START_Y){

			// kabeate_GOAL_180(180);
			//	failsafe_flag=1;
			 break;
		}

		if(failsafe_flag == 1) {
            delete_last_5_logs();
            break;
        }
		if(motor_stop_flag == 1) {
            delete_last_5_logs();
            break;
        }



		Calculate_adati_math();

		Decide_move();
		if(Gx>=20)break;
		while(Gx<=20){
			if(failsafe_flag == 1) {
	            delete_last_5_logs();
	            break;
	        }
			if(motor_stop_flag == 1) {
	            delete_last_5_logs();
	            break;
	        }
		}
		move_one();
	}

	 if((mode ==1||mode==3) &&failsafe_flag!=1){
		 kabeate_GOAL_180(tansaku_Gv);
			for(int i=0;i<=16;i++){
				for(int j=0;j<=16;j++){
					if(!(wall_log_Y[j] & (1 << i))){
						wall_Y[j] |=(1<<i);
					}
					if(!(wall_log_X[j] & (1 << i))){
						wall_X[j] |=(1<<i);
					}

				}
			}}
	 else if(mode ==2 )motor_daikei(Gv,Gv,0,6000,90);

}


void adati_move_goto_start( uint8_t mode ){
	 //senkai_omega_daikei_R(0,400,0,2000,360);
	 motor_daikei_back(0,400,0,1000,180);
	 wall_conf_flag=1;
	 if(mode ==1 ){
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }else if(mode ==2){
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }else if(mode ==3){
		 wall_conf_flag=0;
			FUN_PWM_Setup();
	        FUN_PID_flag=1;
	        FUN_MOTOR_flag = 3;
	        wait_ms(1000);
		 tansaku_Gv =tansaku_Gv_1000;
		 wall_conf_flag=1;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,10000,80);
	 }else{
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }
	kabeate_GOAL_180(tansaku_Gv);
	for(int i=0;i<=Map_Size;i++){
		wall_X[i] |=(1<<0);
		wall_X[i] |=(1<<16);
		wall_Y[i] |=(1<<0);
		//wall_Y[i] |=(1<<2);
		wall_Y[i] |=(1<<16);
	}
	wall_Y[0] |=(1<<1);
	 math_GOAL_X = 0;
	 math_GOAL_Y = 0;

	 if(mode ==1 ){
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }else if(mode ==2){
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }else if(mode ==3){
		 tansaku_Gv =tansaku_Gv_1000;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,10000,80);
	 }else{
		 tansaku_Gv =tansaku_Gv_600;
		 motor_daikei(Gv,tansaku_Gv,tansaku_Gv,4000,80);
	 }



	 //goal後の動きを作る。

	 slalom_flag=0;
	//motor_daikei(600,600,600,2000,180-Gx);
		if(Player_D==90){
			Player_Y--;
			Player_D =270;
		}
		else if(Player_D==270){
			//Player_Y++;
			Player_D =90;
		}
		else if(Player_D==0){
			Player_X--;
			Player_D =180;
		}
		else if(Player_D==180){
			//Player_X++;
			Player_D =0;
		}


	 wall_get_flag=0;
	 Gx=0;

	 for(int move_count= 0;move_count<=1000;move_count++){
		 Gx=0;
		 add_to_history();
		 wall_conf_flag=1;
		//wall_get();

		if(timer_flag==1){
			math_GOAL_X = START_X;
			math_GOAL_Y = START_Y;
		}
		else if(Player_X==math_GOAL_X&&Player_Y==math_GOAL_Y){
			 not_history();
				//add_tansakuhuka_to_history();
			 if(mode ==2 )break;
				 //break;
//			 math_GOAL_X = START_X;
//			 math_GOAL_Y = START_Y;
		}
		if(adati_num[Player_X][Player_Y]==999){
			failsafe_flag=1;
		}

		if(Player_X==START_X&&Player_Y==START_Y){
			 math_GOAL_X = START_X;
			 math_GOAL_Y = START_X;
			// kabeate_GOAL_180(180);
			 break;
		}


		if(failsafe_flag == 1) {
            delete_last_5_logs();
            break;
        }
		if(motor_stop_flag == 1) {
            delete_last_5_logs();
            break;
        }



		Calculate_adati_math();

		Decide_move();
		if(Gx>=20)break;
		while(Gx<=20){
			if(failsafe_flag == 1) {
	            delete_last_5_logs();
	            break;
	        }
			if(motor_stop_flag == 1) {
	            delete_last_5_logs();
	            break;
	        }
		}
		move_one();
	}

	 if((mode ==1||mode==3) &&failsafe_flag!=1){
		 kabeate_GOAL_180(tansaku_Gv);
			for(int i=0;i<=16;i++){
				for(int j=0;j<=16;j++){
					if(!(wall_log_Y[j] & (1 << i))){
						wall_Y[j] |=(1<<i);
					}
					if(!(wall_log_X[j] & (1 << i))){
						wall_X[j] |=(1<<i);
					}

				}
			}}
	 else if(mode ==2 )motor_daikei(Gv,Gv,0,6000,90);

}




int MAX = 0;
int move_num =2;
void Decide_move(){
	move_num = 2;
	MAX = adati_num[Player_X][Player_Y];
	if(Player_D==90){
		if(adati_num[Player_X][Player_Y+1]<=MAX
				&&(!(wall_X[Player_X] & (1 << (Player_Y+1))))){
			MAX = adati_num[Player_X][Player_Y+1];

			move_num = 2;
		}
		if(adati_num[Player_X+1][Player_Y]<=MAX
				&&(!(wall_Y[Player_Y] & (1 << (Player_X+1))))){
			MAX =adati_num[Player_X+1][Player_Y];
			move_num = 45;
		}
		if(adati_num[Player_X-1][Player_Y]<=MAX
				&&(!(wall_Y[Player_Y] & (1 << (Player_X))))){
			MAX = adati_num[Player_X-1][Player_Y];
			move_num = -45;
		}
		if(adati_num[Player_X][Player_Y-1]<=MAX
				&&(wall_X[Player_X] & (1 << (Player_Y+1)))){
			MAX = adati_num[Player_X][Player_Y-1];
			move_num = -2;
		}/*else{
			failsafe_flag=1;
		}*/
	}
	else if(Player_D==270){
		if(adati_num[Player_X][Player_Y-1]<=MAX
				&&(!(wall_X[Player_X] & (1 << Player_Y)))){
			MAX = adati_num[Player_X][Player_Y-1];
			move_num = 2;

		}

		if(adati_num[Player_X-1][Player_Y]<=MAX
				&&(!(wall_Y[Player_Y] & (1 << Player_X)))){
			MAX =adati_num[Player_X-1][Player_Y];
			move_num = 45;
		}
		if(adati_num[Player_X+1][Player_Y]<=MAX
				&&(!(wall_Y[Player_Y] & (1 << (Player_X+1))))){
			MAX = adati_num[Player_X+1][Player_Y];
			move_num = -45;
		}
		if(adati_num[Player_X][Player_Y+1]<=MAX
				&&(wall_X[Player_X] & (1 << (Player_Y)))){
			MAX= adati_num[Player_X][Player_Y+1];
			move_num = -2;
		}/*else{
			failsafe_flag=1;
		}*/
	}

	else if(Player_D==0){
		if(adati_num[Player_X+1][Player_Y]<=MAX
				&&(!(wall_Y[Player_Y] & (1 << (Player_X+1))))){
			MAX = adati_num[Player_X+1][Player_Y];
			move_num = 2;
		}
		if(adati_num[Player_X][Player_Y-1]<=MAX
				&&(!(wall_X[Player_X] & (1 << Player_Y)))){
			MAX = adati_num[Player_X][Player_Y-1];
			move_num = 45;
		}
		if(adati_num[Player_X][Player_Y+1]<=MAX
				&&(!(wall_X[Player_X] & (1 << (Player_Y+1))))){
			MAX = adati_num[Player_X][Player_Y+1];
			move_num = -45;
		}
		if(adati_num[Player_X-1][Player_Y]<=MAX
				&&(wall_Y[Player_Y] & (1 << (Player_X+1)))){
			MAX = adati_num[Player_X-1][Player_Y];
			move_num = -2;
		}/*else{
			failsafe_flag=1;
		}*/
	}
	else if(Player_D==180){
		if(adati_num[Player_X-1][Player_Y]<=MAX
				&&
				(!(wall_Y[Player_Y] & (1 << Player_X)))){
			MAX = adati_num[Player_X-1][Player_Y];
			move_num = 2;
		}
		if(adati_num[Player_X][Player_Y+1]<=MAX
				&&(!(wall_X[Player_X] & (1 << (Player_Y+1))))){
			MAX = adati_num[Player_X][Player_Y+1];
			move_num = 45;
		}
		if(adati_num[Player_X][Player_Y-1]<=MAX
				&&(!(wall_X[Player_X] & (1 << Player_Y)))){
			MAX = adati_num[Player_X][Player_Y-1];
			move_num = -45;
		}
		if(adati_num[Player_X+1][Player_Y]<=MAX
				&&(wall_Y[Player_Y] & (1 << (Player_X)))){
			MAX = adati_num[Player_X+1][Player_Y];
			move_num = -2;
		}/*else{
			failsafe_flag=1;
		}*/
	}
}

void move_one(){
	if(move_num ==2){//straight
		 wall_conf_flag=1;
		slalom_flag=0;
		//wall_kabegire_ALL_START();
		while(1){
			if(Gx>=180){
				//wall_kabegire_ALL_RESET();
				break;
			}
			if(g_sensor[0][0]>=  adati_maekabe_Wall_Threshold[0]&&g_sensor[3][0]>=  adati_maekabe_Wall_Threshold[3]&&Gx<=40){
				move_num = 2;
				//wall_kabegire_ALL_RESET();
				wall_get();
				maekabe_flag=1;
				if(g_sensor[1][0]<=adati_Wall_Threshold[1]){
					move_num = 45;
				}else if(g_sensor[2][0]<=adati_Wall_Threshold[2]){
					move_num = -45;
				}else{
					move_num=-2;
				}
				break;
			}
		}

		if(move_num == 2){
		//motor_daikei(600,600,600,2000,180-Gx);
			if(Player_D==90){
				Player_Y++;
			}
			else if(Player_D==270){
				Player_Y--;
			}
			else if(Player_D==0){
				Player_X++;
			}
			else if(Player_D==180){
				Player_X--;
			}
		}
	}
	if(move_num ==45){
		slalom_R_300(tansaku_Gv);

		if(Player_D==90){
			Player_X++;
			Player_D=0;
		}
		else if(Player_D==270){
			Player_X--;
			Player_D=180;
		}
		else if(Player_D==0){
			Player_Y--;
			Player_D=270;
		}
		else if(Player_D==180){
			Player_Y++;
			Player_D=90;
		}
		slalom_flag=1;
	}
	if(move_num ==-45){
		slalom_L_300(tansaku_Gv);
		if(Player_D==90){
			Player_X--;
			Player_D=180;
		}
		else if(Player_D==270){
			Player_X++;
			Player_D=0;
		}
		else if(Player_D==0){
			Player_Y++;
			Player_D=90;
		}
		else if(Player_D==180){
			Player_Y--;
			Player_D=270;
		}
	}
	if(move_num ==-2){
		if(g_sensor[1][0]>= adati_Wall_Threshold[1]){
			//sensor_kabeate_R(tansaku_Gv);
			kabeate_R(tansaku_Gv);
			if(Player_D==90){
				Player_Y--;
				Player_D=270;
			}
			else if(Player_D==270){
				Player_Y++;
				Player_D=90;
			}
			else if(Player_D==0){
				Player_X--;
				Player_D=180;
			}
			else if(Player_D==180){
				Player_X++;
				Player_D=0;
			}
		}else if(g_sensor[2][0]>= adati_Wall_Threshold[2]){
			//sensor_kabeate_L(tansaku_Gv);
			kabeate_L(tansaku_Gv);
			if(Player_D==90){
				Player_Y--;
				Player_D=270;
			}
			else if(Player_D==270){
				Player_Y++;
				Player_D=90;
			}
			else if(Player_D==0){
				Player_X--;
				Player_D=180;
			}
			else if(Player_D==180){
				Player_X++;
				Player_D=0;
			}
		}else{
			kabeate_180(tansaku_Gv);
			if(Player_D==90){
				Player_Y--;
				Player_D=270;
			}
			else if(Player_D==270){
				Player_Y++;
				Player_D=90;
			}
			else if(Player_D==0){
				Player_X--;
				Player_D=180;
			}
			else if(Player_D==180){
				Player_X++;
				Player_D=0;
			}
		}
	}
}


void INPUT_ADATI_QUEUE(uint16_t x, uint16_t y) {
    QUEUE_X[QUEUE_tail] = x;
    QUEUE_Y[QUEUE_tail] = y;
    QUEUE_tail++;
    if(QUEUE_tail>2000)QUEUE_tail=0;
}

void OUTPUT_ADATI_QUEUE(uint16_t x, uint16_t y) {
    //math_X = QUEUE_X[QUEUE_head];
    //math_Y = QUEUE_Y[QUEUE_head];
    //QUEUE_head = (QUEUE_head + 1) % 2000; // リングバッファ
    //printf("o%d,%d,%d\n\r",QUEUE_X[QUEUE_head],QUEUE_Y[QUEUE_head],QUEUE_tail);
}

void Calculate_adati_math() {
    for (int i = 0; i < Map_Size; i++) {
        for (int j = 0; j < Map_Size; j++) {
            adati_num[i][j] = 999;
        }
    }

    QUEUE_head = 0;
    QUEUE_tail = 0;
    int math_X = math_GOAL_X, math_Y = math_GOAL_Y;
    adati_num[math_X][math_Y] = 0;
    INPUT_ADATI_QUEUE(math_X, math_Y);

    for(int i=0;i<=512;i++){
        OUTPUT_ADATI_QUEUE(math_X, math_Y);
        math_X=QUEUE_X[QUEUE_head];
        math_Y=QUEUE_Y[QUEUE_head];
        QUEUE_head++;
        if(QUEUE_head>2000)QUEUE_head=0;

        if (math_Y < Map_Size - 1 && !(wall_X[math_X] & (1 << (math_Y + 1))) &&
            adati_num[math_X][math_Y + 1] > adati_num[math_X][math_Y] + adati_cost) {
            adati_num[math_X][math_Y + 1] = adati_num[math_X][math_Y] + adati_cost;
            INPUT_ADATI_QUEUE(math_X, math_Y+1);
        }
        if (math_Y > 0 && !(wall_X[math_X] & (1 << math_Y)) &&
            adati_num[math_X][math_Y - 1] > adati_num[math_X][math_Y] + adati_cost) {
            adati_num[math_X][math_Y - 1] = adati_num[math_X][math_Y] + adati_cost;
            INPUT_ADATI_QUEUE(math_X, math_Y - 1);
        }
        if (math_X < Map_Size - 1 && !(wall_Y[math_Y] & (1 << (math_X + 1))) &&
            adati_num[math_X + 1][math_Y] > adati_num[math_X][math_Y] + adati_cost) {
            adati_num[math_X + 1][math_Y] = adati_num[math_X][math_Y] + adati_cost;
            INPUT_ADATI_QUEUE(math_X + 1 ,math_Y);
        }
        if (math_X > 0 && !(wall_Y[math_Y] & (1 << math_X)) &&
            adati_num[math_X - 1][math_Y] > adati_num[math_X][math_Y] + adati_cost) {
            adati_num[math_X - 1][math_Y] = adati_num[math_X][math_Y] + adati_cost;
            INPUT_ADATI_QUEUE(math_X - 1,math_Y);
        }

        if(QUEUE_tail==QUEUE_head){
        	//Gv=0;
        	//for(int i=0;i<=5;i++)LED_Chase_OneByOne();
        }
    }
}


void print_adatimap() {

    for (int i = 0; i < Map_Size; i++) {
        if (i >= 10) {
            printf(" %d ", i);
        } else {
            printf("  %d ", i);
        }
    }
    printf("\n\r");

    for (int j = 0; j < Map_Size; j++) {
        printf("+");
        if (wall_X[j] & (1 << (Map_Size ))) {
            printf("---");
        } else {
            printf("   ");
        }
    }
    printf("+\n\r");

    for (int i = Map_Size - 1; i >= 0; i--) {
        for (int j = 0; j < Map_Size; j++) {
            if (wall_Y[i] & (1 << j)) {
                printf("|");
            } else {
                printf(" ");
            }

            if(Player_X==j&&Player_Y==i){
            	printf(" @ ");
            }else if(adati_num[j][i]>=100){
            	printf("%d",adati_num[j][i]);
            }else if(adati_num[j][i]>=10){
            	printf("%d ",adati_num[j][i]);
            }
            else{
                printf(" %d ",adati_num[j][i]);
            }
        }

        if (wall_Y[i] & (1 << Map_Size)) {
            printf("|");
        } else {
            printf(" ");
        }

        printf("%2d\n\r", i);

        for (int j = 0; j < Map_Size; j++) {
            printf("+");
            if (wall_X[j] & (1 << i)) {
                printf("---");
            } else {
                printf("   ");
            }
        }
        printf("+\n\r");
    }
    // ==========================================
        // ★ ここに座標と角度の出力（ステータス表示）を追加
        // ==========================================
        printf("\n\r");
        printf("=================================\n\r");
        printf(" [PLAYER STATUS]\n\r");
        printf(" Position : (X: %d, Y: %d)\n\r", Player_X, Player_Y);

        // パターンA: 角度をそのまま数値(度数法)で出す場合
        printf(" Direction: %d deg\n\r", Player_D);

        // パターンB: もし0〜3などの向きの数値から文字に変換したい場合
        // (0:北, 1:東, 2:南, 3:西 と仮定した場合の例)
        /*
        const char* dir_str[] = {"North (北)", "East (東)", "South (南)", "West (西)"};
        if (player_angle >= 0 && player_angle < 4) {
            printf(" Direction: %s\n\r", dir_str[player_angle]);
        }
        */
        printf("=================================\n\r");
}





void print_log_adatimap() {

    for (int i = 0; i < Map_Size; i++) {
        if (i >= 10) {
            printf(" %d ", i);
        } else {
            printf("  %d ", i);
        }
    }
    printf("\n\r");

    for (int j = 0; j < Map_Size; j++) {
        printf("+");
        if (wall_X[j] & (1 << (Map_Size ))) {
            printf("---");
        } else {
            printf("   ");
        }
    }
    printf("+\n\r");

    for (int i = Map_Size - 1; i >= 0; i--) {
        for (int j = 0; j < Map_Size; j++) {
            if (wall_Y[i] & (1 << j)) {
                printf("|");
            } else {
                printf(" ");
            }

            if(adati_move_log[j][i] == 1){
            	printf(" 1 ");
            }
            else{
                printf(" 0 ");
            }
        }

        if (wall_Y[i] & (1 << Map_Size)) {
            printf("|");
        } else {
            printf(" ");
        }

        printf("%2d\n\r", i);

        for (int j = 0; j < Map_Size; j++) {
            printf("+");
            if (wall_X[j] & (1 << i)) {
                printf("---");
            } else {
                printf("   ");
            }
        }
        printf("+\n\r");
    }
    // ==========================================
        // ★ ここに座標と角度の出力（ステータス表示）を追加
        // ==========================================
        printf("\n\r");
        printf("=================================\n\r");
        printf(" [PLAYER STATUS]\n\r");
        printf(" Position : (X: %d, Y: %d)\n\r", Player_X, Player_Y);

        // パターンA: 角度をそのまま数値(度数法)で出す場合
        printf(" Direction: %d deg\n\r", Player_D);

        // パターンB: もし0〜3などの向きの数値から文字に変換したい場合
        // (0:北, 1:東, 2:南, 3:西 と仮定した場合の例)
        /*
        const char* dir_str[] = {"North (北)", "East (東)", "South (南)", "West (西)"};
        if (player_angle >= 0 && player_angle < 4) {
            printf(" Direction: %s\n\r", dir_str[player_angle]);
        }
        */
        printf("=================================\n\r");
}


void create_pass()
{
	pass_count = 0;
	for (int i = 0; i <= 256; i++)
	{
		int MAX = 0;
		int move_num = 2;
		MAX = adati_num[Player_X][Player_Y];
		if (Player_D == 90)
		{
			if (adati_num[Player_X][Player_Y + 1] < MAX && (!(wall_X[Player_X] & (1 << (Player_Y + 1)))))
			{
				MAX = adati_num[Player_X][Player_Y + 1];
				move_num = 2;
			}
			if (adati_num[Player_X + 1][Player_Y] < MAX && (!(wall_Y[Player_Y] & (1 << (Player_X + 1)))))
			{
				MAX = adati_num[Player_X + 1][Player_Y];
				move_num = 45;
			}
			if (adati_num[Player_X - 1][Player_Y] < MAX && (!(wall_Y[Player_Y] & (1 << (Player_X)))))
			{
				MAX = adati_num[Player_X - 1][Player_Y];
				move_num = -45;
			}
			if (adati_num[Player_X][Player_Y - 1] < MAX && (wall_X[Player_X] & (1 << (Player_Y + 1))))
			{
				MAX = adati_num[Player_X][Player_Y - 1];
				move_num = -200;
			}
		}
		else if (Player_D == 270)
		{
			if (adati_num[Player_X][Player_Y - 1] < MAX && (!(wall_X[Player_X] & (1 << Player_Y))))
			{
				MAX = adati_num[Player_X][Player_Y - 1];
				move_num = 2;
			}
			if (adati_num[Player_X - 1][Player_Y] < MAX && (!(wall_Y[Player_Y] & (1 << Player_X))))
			{
				MAX = adati_num[Player_X - 1][Player_Y];
				move_num = 45;
			}
			if (adati_num[Player_X + 1][Player_Y] < MAX && (!(wall_Y[Player_Y] & (1 << (Player_X + 1)))))
			{
				MAX = adati_num[Player_X + 1][Player_Y];
				move_num = -45;
			}
			if (adati_num[Player_X][Player_Y + 1] < MAX && (wall_X[Player_X] & (1 << (Player_Y))))
			{
				MAX = adati_num[Player_X][Player_Y + 1];
				move_num = -200;
			}
		}

		else if (Player_D == 0)
		{
			if (adati_num[Player_X + 1][Player_Y] < MAX && (!(wall_Y[Player_Y] & (1 << (Player_X + 1)))))
			{
				MAX = adati_num[Player_X + 1][Player_Y];
				move_num = 2;
			}
			if (adati_num[Player_X][Player_Y - 1] < MAX && (!(wall_X[Player_X] & (1 << Player_Y))))
			{
				MAX = adati_num[Player_X][Player_Y - 1];
				move_num = 45;
			}
			if (adati_num[Player_X][Player_Y + 1] < MAX && (!(wall_X[Player_X] & (1 << (Player_Y + 1)))))
			{
				MAX = adati_num[Player_X][Player_Y + 1];
				move_num = -45;
			}
			if (adati_num[Player_X - 1][Player_Y] < MAX && (wall_Y[Player_Y] & (1 << (Player_X + 1))))
			{
				MAX = adati_num[Player_X - 1][Player_Y];
				move_num = -200;
			}
		}
		else if (Player_D == 180)
		{
			if (adati_num[Player_X - 1][Player_Y] < MAX &&
				(!(wall_Y[Player_Y] & (1 << Player_X))))
			{
				MAX = adati_num[Player_X - 1][Player_Y];
				move_num = 2;
			}
			if (adati_num[Player_X][Player_Y + 1] < MAX && (!(wall_X[Player_X] & (1 << (Player_Y + 1)))))
			{
				MAX = adati_num[Player_X][Player_Y + 1];
				move_num = 45;
			}
			if (adati_num[Player_X][Player_Y - 1] < MAX && (!(wall_X[Player_X] & (1 << Player_Y))))
			{
				MAX = adati_num[Player_X][Player_Y - 1];
				move_num = -45;
			}
			if (adati_num[Player_X + 1][Player_Y] < MAX && (wall_Y[Player_Y] & (1 << (Player_X))))
			{
				MAX = adati_num[Player_X + 1][Player_Y];
				move_num = -200;
			}
		}

		pass[pass_count] = move_num;

		if (move_num == 2)
		{
			if (Player_D == 90)
			{
				Player_Y++;
			}
			else if (Player_D == 270)
			{
				Player_Y--;
			}
			else if (Player_D == 0)
			{
				Player_X++;
			}
			else if (Player_D == 180)
			{
				Player_X--;
			}
		}
		else if (move_num == 45)
		{
			if (Player_D == 90)
			{
				Player_X++;
				Player_D = 0;
			}
			else if (Player_D == 270)
			{
				Player_X--;
				Player_D = 180;
			}
			else if (Player_D == 0)
			{
				Player_Y--;
				Player_D = 270;
			}
			else if (Player_D == 180)
			{
				Player_Y++;
				Player_D = 90;
			}
		}
		else if (move_num == -45)
		{
			if (Player_D == 90)
			{
				Player_X--;
				Player_D = 180;
			}
			else if (Player_D == 270)
			{
				Player_X++;
				Player_D = 0;
			}
			else if (Player_D == 0)
			{
				Player_Y++;
				Player_D = 90;
			}
			else if (Player_D == 180)
			{
				Player_Y--;
				Player_D = 270;
			}
		}
		else if (move_num == -200)
		{
			//pass_count++;
			if (g_sensor_avg[1] >= adati_Wall_Threshold[1])
			{
				// kabeate_R();
				if (Player_D == 90)
				{
					Player_Y--;
					Player_D = 270;
				}
				else if (Player_D == 270)
				{
					Player_Y++;
					Player_D = 90;
				}
				else if (Player_D == 0)
				{
					Player_X--;
					Player_D = 180;
				}
				else if (Player_D == 180)
				{
					Player_X++;
					Player_D = 0;
				}
			}
			else if (g_sensor_avg[2] >= adati_Wall_Threshold[2])
			{
				// kabeate_L();
				if (Player_D == 90)
				{
					Player_Y--;
					Player_D = 270;
				}
				else if (Player_D == 270)
				{
					Player_Y++;
					Player_D = 90;
				}
				else if (Player_D == 0)
				{
					Player_X--;
					Player_D = 180;
				}
				else if (Player_D == 180)
				{
					Player_X++;
					Player_D = 0;
				}
			}
			else
			{
				// kabeate_180();
				if (Player_D == 90)
				{
					Player_Y--;
					Player_D = 270;
				}
				else if (Player_D == 270)
				{
					Player_Y++;
					Player_D = 90;
				}
				else if (Player_D == 0)
				{
					Player_X--;
					Player_D = 180;
				}
				else if (Player_D == 180)
				{
					Player_X++;
					Player_D = 0;
				}
			}
		}

		if (adati_num[Player_X][Player_Y] == 0)
		{
			break;
		}

		pass_count++;
	}


	for (int i = 0; i <= pass_count; i++)
	{
		if (pass[i] == 2)
		{
			for (int j = i + 1; i <= pass_count; j++)
			{
				if (pass[j] == 2)
				{
					pass[i] = pass[i] + 2;
					pass[j] = 0;
				}
				else
				{
					break;
				}
			}
		}
	}
	for (int i = 0; i <= pass_count; i++)
	{
		if (pass[i] == 0)
		{
			for (int j = i; j < pass_count; j++)
			{
				pass[j] = pass[j + 1];
			}
			pass_count--;
			i--;
		}
		pass[pass_count + 1] = 0;
	}
	for (int i = 0; i <= pass_count; i++)
	{
		if (i >= 10 && i % 10 == 0)
		{
			printf("\n");
		}
		printf("%3d", pass[i]);
	}
	printf("\nS_pass_count:%d\n\r", pass_count);

	printf("\n\r");

}
void zenmen_log_map()
{
	zenmen_math_GOAL_count = 0;

	for (int i = 0; i < Map_Size; i++)
	{
		for (int j = 0; j < Map_Size; j++)
		{

			if (!(wall_log_X[i] & (1 << (j))))
			{ // x,y

				zenmen_math_GOAL_X[zenmen_math_GOAL_count] = i;
				zenmen_math_GOAL_Y[zenmen_math_GOAL_count] = j;
				zenmen_math_GOAL_count++;

				if (j != 0)
				{
					zenmen_math_GOAL_X[zenmen_math_GOAL_count] = i;
					zenmen_math_GOAL_Y[zenmen_math_GOAL_count] = j - 1;
					zenmen_math_GOAL_count++;
				}
			}
			if (!(wall_log_Y[j] & (1 << (i))))
			{ // y,x

				if (i != 0)
				{
					zenmen_math_GOAL_X[zenmen_math_GOAL_count] = i - 1;
					zenmen_math_GOAL_Y[zenmen_math_GOAL_count] = j;
					zenmen_math_GOAL_count++;
				}

				zenmen_math_GOAL_X[zenmen_math_GOAL_count] = i;
				zenmen_math_GOAL_Y[zenmen_math_GOAL_count] = j;
				zenmen_math_GOAL_count++;
			}
		}
	}
}

void adati_move_saitan(){
	   float saitan_Gv =1000;
	    float straight_saitan_Gv =3000;
	    float end_Gv =600;
	    for(int i=0;i<=pass_count;i++){
			if(1<=pass[i]&&pass[i]<=40){
				if(pass[i+1]==45||pass[i+1]==-45){
					if(i==0){
						straight(saitan_Gv,end_Gv,90*pass[i]-40);
					}else{
						straight(saitan_Gv,end_Gv,90*pass[i]);
					}
				}else{
					if(i==0){
						straight(straight_saitan_Gv,saitan_Gv,90*pass[i]-40);
					}else{
						straight(straight_saitan_Gv,saitan_Gv,90*pass[i]);
					}
				}


			}
			else if(OOMWARI_R_90_NUM==pass[i]){
				OOMWARI_R_90(saitan_Gv);
			}
			else if(OOMWARI_L_90_NUM==pass[i]){
				OOMWARI_L_90(saitan_Gv);
			}else if(OOMWARI_R_180_NUM==pass[i]){
				OOMWARI_R_180(saitan_Gv);
			}
			else if(OOMWARI_L_180_NUM==pass[i]){
				OOMWARI_L_180(saitan_Gv);
			}else if(45==pass[i]){
				slalom_R(saitan_Gv);
				if(pass[i+1]==-45||pass[i+1]==45){
					slalom_flag=1;
				}
				else{
					slalom_flag=0;
				}
			}else if(-45==pass[i]){
				slalom_L(saitan_Gv);
				if(pass[i+1]==-45||pass[i+1]==45){
					slalom_flag=1;
				}
				else{
					slalom_flag=0;
				}
			}else if(-200==pass[i]){
				kabeate_180(end_Gv);
			}


	    }
	if(1<=pass[pass_count]&&pass[pass_count]<=40){
		straight(saitan_Gv,end_Gv,90*pass[pass_count]);

	}else if(45==pass[pass_count]){
		slalom_R(end_Gv);
	}
	else if(-45==pass[pass_count]){
		slalom_L(end_Gv);
	}else if(-200==pass[pass_count]){
		kabeate_180(end_Gv);
	}

}
