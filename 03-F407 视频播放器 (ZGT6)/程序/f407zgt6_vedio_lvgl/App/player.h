#ifndef __PLAYER_H
#define __PLAYER_H

#include "stm32f4xx.h"

/* ============================================================================
 *  视频播放引擎（纯播放核：双块流水线 + OSD 块级零重叠裁剪 + EOF 音频排空）
 *
 *  说明：本模块不依赖 UI、触摸或按键；播完通知通过 Player_SetFinishedCallback()
 *        回调解耦，SD 文件扫描与流读取分别由 media_library / video_stream 承担。
 * ========================================================================== */

/* 悬浮播放条几何高度（恰好与 320x480 的 48px 视频块边界对齐：
 *   顶栏 0..47 = 块 0，底栏 384..479 = 块 8..9，中间 48..383 = 块 1..7） */
#define PLAYER_OSD_TOP_H        48u
#define PLAYER_OSD_BOT_H        96u
#define PLAYER_OSD_HOLE_Y0      PLAYER_OSD_TOP_H
#define PLAYER_OSD_HOLE_Y1      (480u - PLAYER_OSD_BOT_H - 1u)

typedef enum {
    PLAYER_STOPPED = 0,         /* 菜单态 / 未播放 */
    PLAYER_PLAYING,             /* 正在全屏播放 */
    PLAYER_PAUSED,              /* 暂停（画面定格） */
    PLAYER_FINISHED,            /* 播放结束（定格在最后一帧） */
    PLAYER_SWITCHING            /* 正在切换/打开文件 */
} player_state_t;

typedef struct {
    player_state_t state;
    uint8_t        cur_index;
    uint8_t        file_count;
    uint8_t        sd_ok;
    uint8_t        volume;              /* 0..63 */
    uint8_t        muted;               /* 0/1 */
    uint16_t       width;
    uint16_t       height;
    uint16_t       target_fps;
    uint32_t       cur_frame;
    uint32_t       total_frames;
    uint32_t       real_fps;
    uint32_t       push_us;
    uint32_t       audio_underruns;
    uint32_t       sd_mb;
    uint32_t       list_gen;            /* 文件列表变更版本 */
} player_status_t;

typedef void (*player_finished_cb_t)(void);

/* 创建状态互斥锁并初始化 WM8978 + I2S2（调度器启动前调用）；0=成功 */
uint8_t Player_Init(uint8_t volume);

/* 创建 reader / display 两个播放任务（调度器启动前调用）；0=成功 */
uint8_t Player_StartTasks(void);

/* 注册播放结束回调（可选，在 display 任务排空片尾音频后触发） */
void    Player_SetFinishedCallback(player_finished_cb_t cb);

/* 播放控制命令（线程安全，供 UI / 按键调用） */
void    Player_CmdPlay(uint8_t index);
void    Player_CmdStop(void);
void    Player_CmdPlayPause(void);
void    Player_CmdNext(void);
void    Player_CmdPrev(void);
void    Player_CmdReplay(void);
void    Player_CmdSeekFrame(uint32_t frame);
void    Player_CmdSetVolume(uint8_t vol);
void    Player_CmdSetMuted(uint8_t muted);
void    Player_CmdRescanSD(void);

/* 通知播放引擎当前 OSD 悬浮条是否显示（用于块级精确裁剪，避免覆盖 UI） */
void    Player_SetOsdVisible(uint8_t visible);

/* 获取运行状态快照 */
void    Player_GetStatus(player_status_t *out);

#endif /* __PLAYER_H */
