// ペンの動作 (make_pen_events.py で生成). 行 = path_data.h の行番号 (100 ms 単位)
#define PEN_UP (-1)
#define PEN_EVENT_NUM 8
const short pen_event_row[PEN_EVENT_NUM] = { 49, 270, 330, 533, 581, 747, 788, 870 };
// 0 = 黒, 1 = 緑, 2 = 赤, 3 = 黄 (色を選んでペンを下ろす), PEN_UP = ペンを上げる
const short pen_event_act[PEN_EVENT_NUM] = { 0, PEN_UP, 1, PEN_UP, 2, PEN_UP, 3, PEN_UP };
//   行   49 (  4.9 s): 黒 を選んでペンを下ろす
//   行  270 ( 27.0 s): ペンを上げる
//   行  330 ( 33.0 s): 緑 を選んでペンを下ろす
//   行  533 ( 53.3 s): ペンを上げる
//   行  581 ( 58.1 s): 赤 を選んでペンを下ろす
//   行  747 ( 74.7 s): ペンを上げる
//   行  788 ( 78.8 s): 黄 を選んでペンを下ろす
//   行  870 ( 87.0 s): ペンを上げる
