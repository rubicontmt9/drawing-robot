// ペンの動作 (make_pen_events.py で生成). 行 = path_data.h の行番号 (100 ms 単位)
#define PEN_UP (-1)
#define PEN_EVENT_NUM 8
const short pen_event_row[PEN_EVENT_NUM] = { 46, 249, 307, 496, 542, 682, 723, 802 };
// 0 = 黒, 1 = 緑, 2 = 赤, 3 = 黄 (色を選んでペンを下ろす), PEN_UP = ペンを上げる
const short pen_event_act[PEN_EVENT_NUM] = { 0, PEN_UP, 1, PEN_UP, 2, PEN_UP, 3, PEN_UP };
//   行   46 (  4.6 s): 黒 を選んでペンを下ろす
//   行  249 ( 24.9 s): ペンを上げる
//   行  307 ( 30.7 s): 緑 を選んでペンを下ろす
//   行  496 ( 49.6 s): ペンを上げる
//   行  542 ( 54.2 s): 赤 を選んでペンを下ろす
//   行  682 ( 68.2 s): ペンを上げる
//   行  723 ( 72.3 s): 黄 を選んでペンを下ろす
//   行  802 ( 80.2 s): ペンを上げる
