#include "Key.h"

uint8_t key_timer = 0;

struct keys key[Key_num]={{0,0,0,0},{0,0,0,0},{0,0,0,0}};



void key_scan(void)
{
			

	if(key_timer>=2)
	{

		
//			if( DL_GPIO_readPins(KEY_PORT,KEY_PIN_21_PIN) == KEY_PIN_21_PIN)  key[0].pin_sta = 1;
//					else   key[0].pin_sta = 0;
			
//			if( DL_GPIO_readPins(KEY_KEY1_PORT,KEY_KEY1_PIN) == KEY_KEY1_PIN)  key[0].pin_sta = 1;
//					else   key[0].pin_sta = 0;
		
//			if( DL_GPIO_readPins(KEY_KEY2_PORT,KEY_KEY2_PIN) == KEY_KEY2_PIN)  key[0].pin_sta = 1;
//					else   key[0].pin_sta = 0;
//		
//			if( DL_GPIO_readPins(KEY_KEY3_PORT,KEY_KEY3_PIN) == KEY_KEY3_PIN)  key[1].pin_sta = 1;
//					else   key[1].pin_sta = 0;
		
			if( DL_GPIO_readPins(KEY_KEY4_PORT,KEY_KEY4_PIN) == KEY_KEY4_PIN)  key[2].pin_sta = 1;
					else   key[2].pin_sta = 0;

		key[0].pin_sta = 1;
		key[1].pin_sta = 1;
		
			for(int i = 0;i<Key_num;i++)
			{
//				printf("start:%d\r\n",i);
				switch (key[i].single_flag)
				{
					case 0 :
					{			
//						printf("%d:%d\r\n", i,key[i].pin_sta);
						if(key[i].pin_sta == 0)
						{
							key[i].single_flag = 1;
							key[i].long_flag = 0;
//							printf("2\r\n");

						}

						break;
					}
					
					case 1 :
					{
						if(key[i].pin_sta == 0)
						{
							key[i].single_flag = 2;
							
						}
						
						
						break;
					}
					
					case 2 :
					{
//						printf("%d:%d\r\n", i,key[i].pin_sta);
//						printf("%d:%d\r\n", i,key[i].long_flag);
						key[i].long_flag ++;
						if(key[i].pin_sta == 1)
						{
//						printf("%d:%d\r\n", i,key[i].pin_sta);
							if(key[i].long_flag >50)
							{
								key[i].mode = 2;
								key[i].single_flag = 0;
//						printf("mode%d:%d\r\n", i,key[i].mode);
							}
							else
							{
								key[i].mode = 1;
								key[i].single_flag = 0;
//						printf("mode%d:%d\r\n", i,key[i].mode);
							}
						}
						
						
						break;
					}

				
				}
				
				
			}
			
		
		
		key_timer =0;
	}
	


}