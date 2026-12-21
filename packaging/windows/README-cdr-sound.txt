onair_dra.dll
CDR（中国数字音频广播）的声音插件，DRA+ 解码器


放在哪里
--------
和 sdroxide.exe 放在同一个文件夹。几秒钟后就会出声，不用重启。


从哪里来
--------
源代码：https://github.com/maliwen2015/ffmpeg_cavs_dra
        2026-08-14 的版本，ffmpeg-7.1.2_cavs_dra.patch 里的 dradec.c，
        作者按 MIT 许可发布（LICENSE-ffmpeg_cavs_dra.txt）
编译方法：OnAir SDR 5.3 的 tools/addons/dra
编译记录：@RUN@
SHA-256：@SHA256@


请注意
------
DRA+ 是否受专利保护、这份源代码最初来自哪里，都没有核实过，OnAir 的说明里也是这样写的。
能不能用，请按当地的法律自己判断。请不要转发或公开这个文件。

它不是 sdroxide 或 OnAir 的一部分，有问题请不要报告给它们的作者。


In English
----------
The DRA+ decoder that gives CDR stations their sound. Put it beside sdroxide.exe;
no restart is needed. It is built from maliwen2015's published source (MIT licence)
with the script OnAir SDR has for it. Whether DRA+ is patented, and where that
source first came from, has not been verified: whether you may use it is for you to
judge, and please do not pass this file on. It is part of neither sdroxide nor
OnAir.
