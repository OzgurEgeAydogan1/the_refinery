#!/bin/bash
set -e

# Target installation directory
INSTALL_DIR="/opt/limxsdk"
INCLUDE_DIR="$INSTALL_DIR/include"
LIB_DIR="$INSTALL_DIR/lib"

echo "Installing Pointfoot SDK to $INSTALL_DIR..."

# Create directories if they don't exist
sudo mkdir -p "$INCLUDE_DIR"
sudo mkdir -p "$LIB_DIR"

# Copy headers
echo "Copying headers..."
sudo cp -r include/limxsdk "$INCLUDE_DIR/"

# Detect architecture and copy appropriate .so file
ARCH=$(uname -m)
if [ "$ARCH" == "x86_64" ]; then
    SRC_LIB="lib/amd64/libpointfoot_sdk_lowlevel.so"
elif [ "$ARCH" == "aarch64" ]; then
    SRC_LIB="lib/aarch64/libpointfoot_sdk_lowlevel.so"
elif [ "$ARCH" == "armv7l" ]; then
    SRC_LIB="lib/arm32/libpointfoot_sdk_lowlevel.so"
else
    echo "Unsupported architecture: $ARCH"
    exit 1
fi

echo "Copying library $SRC_LIB..."
sudo cp "$SRC_LIB" "$LIB_DIR/"

# Update linker cache
echo "Updating dynamic linker cache..."
sudo ldconfig

echo "Installation complete."
echo "Library installed to: $LIB_DIR/libpointfoot_sdk_lowlevel.so"
echo "Headers installed to: $INCLUDE_DIR/limxsdk"

