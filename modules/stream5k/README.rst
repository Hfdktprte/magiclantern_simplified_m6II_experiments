5K mode
========

Native M6II 1.1.1 1:1 movie source, using Canon MechalessStart/Stop.
Movie -> 5K Stream: Enable/Disable. Requires Canon 4K 23.98, 1x LiveView
and mlv_lite. RAW video uses a 5232x2944 maximum window, excluding Canon's 144 optical-black
columns. All normal aspect-ratio options are available: wider ratios reduce
height and taller ratios reduce width. Dimensions are aligned for CRX.
Source timing is 23.976 fps (Canon 23.98). Disable exits the native source;
incompatible Canon settings suspend the source after recording drains.
The Enable selection is saved and stays selected until explicitly disabled.
Returning to compatible Canon settings reactivates the source.
SET uses Canon's native 10x focus zoom after the current recording drains.
There is no separate 4K LiveView restart before zoom. SET returns to 1x;
5K resumes automatically while Enable remains selected.
A mode-dial change lets Canon own its LiveView transition.

:Author: Magic Lantern contributors
:License: GPL
:Summary: M6II native 5K 1:1 movie source
