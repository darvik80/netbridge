savedcmd_/src/hosts/linux-kmod/netbridge.mod := printf '%s\n'   nb_codec.o nb_link.o nb_net.o nb_genl.o | awk '!x[$$0]++ { print("/src/hosts/linux-kmod/"$$0) }' > /src/hosts/linux-kmod/netbridge.mod
