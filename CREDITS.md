# Credits

heatlayer's code is original and MIT-licensed (see [LICENSE](LICENSE)). No code was copied from the projects
below; what they gave us are facts about the hardware and interfaces, which we checked against our own camera and
headset. They are credited because their published work showed the way.

## InfiRay P2 Pro frame format

The P2 Pro's USB stream (256 × 384 YUYV at 25 fps: the camera's own picture in the top half, temperatures as
16-bit kelvin × 64 in the bottom half) agrees with what these projects documented first:

- [LeoDJ/P2Pro-Viewer](https://github.com/LeoDJ/P2Pro-Viewer) (MIT)
- [ks00x/p2pro-live](https://github.com/ks00x/p2pro-live) (MIT)
- [stanelie/p2-viewer](https://github.com/stanelie/p2-viewer) (no licence stated; only its description of the
  frame layout was consulted)
- the community P2 Pro reverse-engineering thread on the EEVblog forum

heatlayer's USB reader (`lib/uvclite.py`) is a plain UVC 1.x client written from the USB Video Class
specification; it sends no vendor-specific commands to the camera.

## SteamVR room-depth mesh

The fact that SteamVR's passthrough depth mesh can be read by a background OpenVR client, and the names of the
queues that carry it, were first published by
[FramePort](https://github.com/spoopyghosty0/frameport) (GPL-3.0), in its `docs/mr/PHASE0.md`. heatlayer's reader
(`src/thermal-roomview.h`) was written separately, from Valve's OpenVR headers, and contains none of FramePort's
code.

## Pose at capture time

The idea of placing a camera-derived result in the room with the head pose at the moment the camera took the
picture, rather than pinning it to the head, comes from [Frametop](https://github.com/Frametop/frametop) (MIT), which
does this for its hand tracking. heatlayer's version (`src/thermal-posering.h`) is its own code; none of Frametop's
code is used. When Frametop's hand tracker is running, heatlayer also reads the hand shapes it publishes (its
documented hands file) so hands get their own depth (`src/thermal-hands.h`, our own reader of that format).

## OpenVR

heatlayer builds against [OpenVR](https://github.com/ValveSoftware/openvr) (BSD-3-Clause), using the `openvr.h`
header and `libopenvr_api.so` already installed with SteamVR on the headset; neither is included in this
repository. `src/thermal-roomview.h` re-declares a few types and a function-table layout from `openvr_capi.h` so it
can call interfaces the C++ header does not declare. For those declarations, Valve's notice:

```
Copyright (c) 2015, Valve Corporation
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation and/or
other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors
may be used to endorse or promote products derived from this software without
specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

## The mount

The printed camera mount is a separate design, published on its own as a remix of Steffan "Ruu" Donal's
[Bonn Mounts](https://www.printables.com/model/1902859) under GPL-3.0, as the original requires. It is not part of
this repository, and the software does not use or include any of it, so the mount's licence does not apply to the
code here.
