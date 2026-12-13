/* athn: the few Linux type names ath9k's ar9003_eeprom.h uses (freestanding) */
#ifndef _ATHN_COMPAT_LINUX_TYPES_H
#define	_ATHN_COMPAT_LINUX_TYPES_H
typedef unsigned char		u8;
typedef unsigned short		u16;
typedef unsigned int		u32;
typedef unsigned long long	u64;
typedef signed char		s8;
typedef short			s16;
typedef int			s32;
typedef signed char		int8_t;
typedef short			int16_t;
typedef int			int32_t;
typedef unsigned char		uint8_t;
typedef unsigned short		uint16_t;
typedef unsigned int		uint32_t;
typedef u16			__le16;
typedef u32			__le32;
typedef u16			__be16;
typedef u32			__be32;
typedef u64			__be64;
typedef u64			dma_addr_t;
#define	__packed	__attribute__((__packed__))
typedef int			bool;
#define	true	1
#define	false	0
#define	__packed	__attribute__((__packed__))
#endif
