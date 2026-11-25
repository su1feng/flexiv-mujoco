#!/bin/sh
cd "$(dirname "$0")/FlexivElementsStudio" || exit 1
export LD_LIBRARY_PATH="$PWD/lib:$LD_LIBRARY_PATH"
export QT_QPA_PLATFORM_PLUGIN_PATH="$PWD/plugins"
export QTWEBENGINE_DISABLE_SANDBOX=1
exec ./FlexivElementsStudio -p ubuntu_pc
