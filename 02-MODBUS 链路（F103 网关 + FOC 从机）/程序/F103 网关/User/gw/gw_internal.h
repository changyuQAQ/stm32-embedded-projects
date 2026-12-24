#ifndef __GW_INTERNAL_H
#define __GW_INTERNAL_H

#include "sys.h"
#include "iso_tp.h"

/* ==========================================================================
 * 网关内部协作接口（仅限 gw_core.c <-> gw_diag.c 使用，不对外暴露）
 * ==========================================================================*/

/* 网关主数据面 -> 供诊断/自检模块注入请求、推进应答与访问 ISO-TP 通道 */
void         gw_handle_request_ex(const u8 *d, u8 len, u8 origin);
void         gw_rsp_kick(void);
isotp_ctx_t *gw_isotp_ctx(void);

/* 诊断/自检模块 -> 供 gw_mb_done() 回调交付板内自检事务结果 */
void         gw_selftest_on_done(u8 status, const u8 *data, u16 len);

#endif /* __GW_INTERNAL_H */
