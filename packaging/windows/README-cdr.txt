sdroxide @VERSION@
加上 CDR（中国数字音频广播，GY/T 268）接收的 sdroxide 1.8.1，非官方版本。

  源代码：@SOURCE@
  官方版本：https://github.com/dividebysandwich/sdroxide

CDR 的问题请不要报告给 sdroxide 或 OnAir 的作者。


怎么用
------
1. 整个文件夹放在任意位置，运行里面的 sdroxide.exe。
2. 频率对准电台，在模式菜单的「广播」一栏选 CDR。
3. 接收框里会出现 CDR 按钮，解出节目后变亮。点它可以看台名、信号和文字，
   并选择节目：模拟节目、节目 1、节目 2……

刚调到一个台时先放模拟节目，数字节目在后台接收。之后只放你选的那个：数字信号断了
会写明，不会自动换成模拟节目，因为两边的内容可能不一样。

收音设备的采样率建议 1 MHz 以上，不能低于 512 kHz。


和官方版本一起用
----------------
两个程序共用一份设置，不要同时开。

官方版本不认识 CDR 这个模式。用过 CDR 再打开官方版本，它会把记着 CDR 的那几个设置
文件（上次的状态、各波段的记忆、存过 CDR 电台的频道列表）改名为 .bak，并从默认值
开始。想换回去，请先备份这个文件夹：
%APPDATA%\sdroxide\sdroxide\config


声音
----
CDR 的声音用 DRA+ 编码。这种编码是否受专利保护并不清楚，所以这里没有它的解码器。
没有解码器时，除了声音都能接收。

解码器是一个文件 onair_dra.dll，放在 sdroxide.exe 旁边，几秒钟后就会出声，不用重启。
怎样编译它，见 OnAir 的说明：
https://github.com/adswill/OnAir-SDR/blob/main/docs/CODECS.md

这个解码器只解码 DRA+ 的基本部分，不解码管高音和立体声的扩展部分。32 kbps 左右的
节目因此是单声道，高音只到 6 kHz 左右，听起来有点闷，这是正常的。


许可
----
sdroxide 按 GPL 第 3 版或更新版本发布（LICENSE.txt），其中的 DeepCW 模型按 AGPL
第 3 版发布（LICENSE-deepcw.txt）。CDR 解码器移植自 OnAir SDR，附加条款见
LICENSE-cdr-additional-terms.md：

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
OnAir contributors: https://github.com/adswill/OnAir-SDR/blob/main/CONTRIBUTORS.md


In English
----------
This is sdroxide 1.8.1 with reception of CDR (China Digital Radio) added. It is
not an official release: please do not report problems with CDR to the authors of
sdroxide or OnAir. Pick CDR on the Broadcast tab of the mode menu, right of SPEC.
Its sound needs the DRA+ add-on onair_dra.dll beside sdroxide.exe, which is not
included; see docs/CODECS.md of OnAir SDR. The add-on decodes the base layer only:
programmes of about 32 kbit/s are mono and end at about 6 kHz. The source is at the
address on top.

It shares its settings with the official program, which does not know the CDR mode:
opened after CDR was used, that one sets the files that mention it aside as .bak
(the last session, the band memories, a channel list holding a CDR station). Back up
%APPDATA%\sdroxide\sdroxide\config before going back.
