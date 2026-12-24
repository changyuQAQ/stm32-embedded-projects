/*-----------------------------------------------------------------------*/
/* Low level disk I/O module SKELETON for FatFs     (C)ChaN, 2025        */
/*-----------------------------------------------------------------------*/
/* If a working storage control module is available, it should be        */
/* attached to the FatFs via a glue function rather than modifying it.   */
/* This is an example of glue functions to attach various exsisting      */
/* storage control modules to the FatFs module with a defined API.       */
/*-----------------------------------------------------------------------*/

#include "ff.h"			/* Basic definitions of FatFs */
#include "diskio.h"		/* Declarations FatFs MAI */
#include <string.h>

/* Example: Declarations of the platform and disk functions in the project */
#include "SD_Card.h"

/* CCM RAM (0x10000000..0x1000FFFF) 不可被 SDIO DMA 访问：
 * 当 FreeRTOS 任务栈落在 CCM 上时，FatFs 传入栈上缓冲需经此 512B SRAM1 中转。 */
static uint8_t s_sd_bounce[512] __attribute__((section(".dma_buf"), aligned(4)));

static inline uint8_t is_ccm_addr(const void *p)
{
	uint32_t a = (uint32_t)p;
	return (uint8_t)((a >= 0x10000000u) && (a < 0x10010000u));
}

/* Example: Mapping of physical drive number for each drive */
#define SPI_FLASH	0	/* Map FTL to physical drive 0 */
#define SD_CARD		1	/* Map MMC/SD card to physical drive 1 */


/*-----------------------------------------------------------------------*/
/* Get Drive Status                                                      */
/*-----------------------------------------------------------------------*/

DSTATUS disk_status (
	BYTE pdrv		/* Physical drive nmuber to identify the drive */
)
{
	DSTATUS stat;
	int result;

	switch (pdrv)
	{
		case SPI_FLASH :
			result = STA_NOINIT;

			// translate the reslut code here

			return stat;

		case SD_CARD :
			result = SD_GetStatus();

			// translate the reslut code here
			if(result == 0)
			{
				stat = RES_OK;
			}else
			{
				stat = RES_ERROR;
			}
			return stat;
	}
	return STA_NOINIT;
}



/*-----------------------------------------------------------------------*/
/* Inidialize a Drive                                                    */
/*-----------------------------------------------------------------------*/

DSTATUS disk_initialize (
	BYTE pdrv				/* Physical drive nmuber to identify the drive */
)
{
	DSTATUS stat;
	int result;

	switch (pdrv)
	{
		case SPI_FLASH :
			result = STA_NOINIT;

			// translate the reslut code here

			return stat;

		case SD_CARD :
			result = SD_Init();

			// translate the reslut code here
			if(result == 0)
			{
				stat = RES_OK;
			}else
			{
				stat = RES_ERROR;
			}
			return stat;
	}
	return STA_NOINIT;
}



/*-----------------------------------------------------------------------*/
/* Read Sector(s)                                                        */
/*-----------------------------------------------------------------------*/

DRESULT disk_read (
	BYTE pdrv,		/* Physical drive nmuber to identify the drive */
	BYTE *buff,		/* Data buffer to store read data */
	LBA_t sector,	/* Start sector in LBA */
	UINT count		/* Number of sectors to read */
)
{
	DRESULT res;
	int result;

	switch (pdrv)
	{
		case SPI_FLASH :
			// translate the arguments here

			result = RES_PARERR;

			// translate the reslut code here

			return res;

		case SD_CARD :
		{
			uint8_t retry;

			/* 栈缓冲位于 CCM 时逐扇区经 SRAM1 中转，避免 DMA 踩无效地址 */
			if (is_ccm_addr(buff))
			{
				UINT s;
				for (s = 0; s < count; s++)
				{
					res = disk_read(pdrv, s_sd_bounce, sector + s, 1);
					if (res != RES_OK) return res;
					memcpy(buff + (s * 512u), s_sd_bounce, 512u);
				}
				return RES_OK;
			}

			res = RES_ERROR;
			for (retry = 0; retry < 3; retry++)
			{
				uint32_t wait = 2000;

				result = SD_ReadMultiBlocks(buff, (uint64_t)sector * 512ULL, 512, count);
				if (result == SD_OK)
				{
					result = SD_WaitReadOperation();
				}
				if (result == SD_OK)
				{
					while (SD_GetStatus() != SD_TRANSFER_OK && wait > 0)
					{
						wait--;
					}
					if (wait == 0)
					{
						result = SD_ERROR;
					}
				}

				if (result == SD_OK)
				{
					res = RES_OK;
					break;
				}

				/* Abort transfer state and wait for card ready before retrying */
				(void)SD_StopTransfer();
				{
					uint32_t rwait = 1000;
					while (SD_GetStatus() != SD_TRANSFER_OK && rwait > 0)
					{
						rwait--;
					}
				}
			}
			return res;
		}
	}

	return RES_PARERR;
}



/*-----------------------------------------------------------------------*/
/* Write Sector(s)                                                       */
/*-----------------------------------------------------------------------*/

#if FF_FS_READONLY == 0

DRESULT disk_write (
	BYTE pdrv,			/* Physical drive nmuber to identify the drive */
	const BYTE *buff,	/* Data to be written */
	LBA_t sector,		/* Start sector in LBA */
	UINT count			/* Number of sectors to write */
)
{
	DRESULT res;
	int result;

	switch (pdrv)
	{
		case SPI_FLASH :
			// translate the arguments here

			result = RES_PARERR;

			// translate the reslut code here

			return res;

		case SD_CARD :
			if (is_ccm_addr(buff))
			{
				UINT s;
				for (s = 0; s < count; s++)
				{
					memcpy(s_sd_bounce, buff + (s * 512u), 512u);
					res = disk_write(pdrv, s_sd_bounce, sector + s, 1);
					if (res != RES_OK) return res;
				}
				return RES_OK;
			}

			result = SD_WriteMultiBlocks((uint8_t*)buff, (uint64_t)sector * 512ULL, 512, count);
			if (result == SD_OK)
			{
				result = SD_WaitWriteOperation();
			}
			while (SD_GetStatus() != SD_TRANSFER_OK);

			if (result == SD_OK)
			{
				res = RES_OK;
			}else
			{
				res = RES_ERROR;
			}
			return res;
	}

	return RES_PARERR;
}

#endif


/*-----------------------------------------------------------------------*/
/* Miscellaneous Functions                                               */
/*-----------------------------------------------------------------------*/

DRESULT disk_ioctl (
	BYTE pdrv,		/* Physical drive nmuber (0..) */
	BYTE cmd,		/* Control code */
	void *buff		/* Buffer to send/receive control data */
)
{
	DRESULT res = RES_PARERR;

	switch (pdrv)
	{
		case SPI_FLASH :

			// Process of the command for the RAM drive

			return res;

		case SD_CARD :

			// Process of the command for the MMC/SD card

			return res;
	}

	return RES_PARERR;
}

