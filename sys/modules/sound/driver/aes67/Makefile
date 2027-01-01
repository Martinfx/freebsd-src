# Experimental, not connected to the build.
.PATH: ${SRCTOP}/sys/dev/sound/aes67

KMOD=	snd_aes67
SRCS=	bus_if.h channel_if.h device_if.h mixer_if.h
SRCS+=	opt_inet.h opt_inet6.h opt_snd.h
SRCS+=	snd_aes67.c

.include <bsd.kmod.mk>
