string      id
string      taskId
string      msgID
uint8       control          # uint 灯光控制 0-全部关闭 0x01-近光灯请求 0x02-远光灯请求 0x04-盲区照明灯请求 0x08-前工作照明灯请求
                              #             0x10-平台工作照明灯请求 0x20-雾灯请求 0x40-喇叭请求(比如0x11，表示同时开启近光灯和平台工作照明灯)
