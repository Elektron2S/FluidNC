// Copyright (c) 2026 - Raul Trombin
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Error.h"

class Channel;

namespace Bytecode {
    // True when "laser_bytecode: true" is set in config.yaml.
    bool enabled();

    // Decodes and executes one ">..." bytecode line.  Must run on the protocol task.
    Error execute(const char* line, Channel& channel);
}
