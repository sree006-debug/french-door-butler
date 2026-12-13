# Copyright 2026 Sreekeerthi M
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Make ``butler_robot`` importable when pytest runs from the source tree.

Once the package is built with colcon (M3) the installed copy is used and this
path entry is harmless.
"""

import os
import sys

_PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
for _p in (_PKG_ROOT, _TEST_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)
