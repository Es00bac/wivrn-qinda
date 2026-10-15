// SPDX-License-Identifier: GPL-3.0-or-later
// QindaXR: the pen's tilt and twist from printed markers seen by a Quest
// passthrough camera (Passthrough Camera API: Camera2 with the
// horizonos.permission.HEADSET_CAMERA permission). The markers and the maths
// are in client/qinda/marker_core.h. Results go to QindaXR on the WiVRn
// server's machine as JSON lines over UDP:
//   {"t":"pen","seq":n,"q":[w,x,y,z],"err":px,"faces":n,"strips":n,"px":n}
//     the pen cube's rotation in the tablet (board) frame, per camera frame
//     where the cube and a strip were both seen;
//   {"t":"stats",...} every two seconds: camera, size, rate, detection time,
//     how often each marker was seen, and any error.
#pragma once

#include <netinet/in.h>

#include <cstdint>
#include <memory>
#include <variant>

namespace qinda
{

class marker_tracker
{
public:
	explicit marker_tracker(std::variant<in_addr, in6_addr> server, uint16_t port = 9761);
	~marker_tracker();
	marker_tracker(const marker_tracker &) = delete;
	marker_tracker & operator=(const marker_tracker &) = delete;

	struct impl;

private:
	std::shared_ptr<impl> d;
};

} // namespace qinda
