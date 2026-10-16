# WiVRn Qinda

QindaXR's build of the WiVRn 26.9 headset client. It adds one thing: the
Quest's passthrough cameras watch printed markers on a drawing tablet and
on the pen, and the pen's tilt and twist go to QindaXR (see QindaXR's
`docs/TABLET_CANVAS.md`). Everything else is upstream WiVRn 26.9 (tag
`upstream-26.9`, the release tarball the server's `media-libs/wivrn-26.9`
builds); the network protocol is unchanged, so it pairs with the stock
26.9 server.

- `client/qinda/marker_core.*`: platform-neutral tracking. tag25h9
  AprilTags, a multi-tag PnP for the pen cube and the tablet strips, and the
  cube's rotation in the tablet frame.
- `client/android/marker_tracker.*`: Passthrough Camera API capture
  (`horizonos.permission.HEADSET_CAMERA`), about 1280x960 YUV at 30 fps,
  intrinsics scaled to the stream, results to QindaXR as JSON lines on UDP
  9761 of the WiVRn server's address: the pen cube's rotation in the tablet
  frame (`pen`), each tablet strip's pose in the head's frame as it is now
  (`board`: the lens pose from the camera characteristics, and the head's
  motion since the exposure from the runtime, so QindaXR can lay the canvas
  on the tablet), and `stats`. Started by the stream scene. Horizon OS takes
  the camera away without a callback when the app leaves the foreground
  (headset off, Quest menu), so a camera quiet for 3 s is reopened.
- `client/CMakeLists.txt`: fetches AprilTag 3.4.3 (BSD-2) like WiVRn's
  other dependencies.
- `AndroidManifest.xml`: the camera permissions.

Package `org.meumeu.wivrn.qinda`, label "WiVRn Qinda": it installs beside
the store's WiVRn.

## Build (on qinda)

```sh
qinda/build-apk        # signed release APK: build/outputs/apk/release/
qinda/test/run         # desktop test of the tracking core (synthetic images)
```

`qinda/build-apk` lists its prerequisites (all through Portage or the
Portage-provided sdkmanager). The signing key stays in
`~/.config/qindaxr/wivrn-signing`.

## Install

Developer mode on the Quest (Meta Horizon app: Devices, Developer Mode),
the headset on USB, then `adb install -r <apk>`. Pair it once like any
headset (`wivrnctl pair --duration 10` on qinda, enter the PIN), and allow
the camera when it asks. Print the markers with QindaXR's
`qindaxr-print-markers`.
