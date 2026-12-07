CXX        := clang++
XPSDK_DIR  ?= .work/XPSDK/SDK

XREAL_DIR  := deps/xbx-driver-macos
TIR5_DIR   := deps/trackir5-driver-macos

XREAL_LIB  := $(XREAL_DIR)/build/libxreal_xbx.a
TIR5_LIB   := $(TIR5_DIR)/build/libtrackir5.a
LIBUSB_A   := /opt/homebrew/lib/libusb-1.0.a

PLUGIN_NAME := XBXHeadTrack
BUILD_DIR   := build
BUNDLE_DIR  := $(BUILD_DIR)/$(PLUGIN_NAME)
OUT_XPL     := $(BUNDLE_DIR)/mac_x64/$(PLUGIN_NAME).xpl
TEST_BIN    := $(BUILD_DIR)/test_headtrack_math

COMMON_FLAGS := -std=c++17 -arch arm64 -O2 -Wall -Wextra -Wpedantic -fPIC -Iinclude
CXXFLAGS := $(COMMON_FLAGS) -fvisibility=hidden \
            -DAPL=1 -DIBM=0 -DLIN=0 \
            -DXPLM200=1 -DXPLM210=1 -DXPLM300=1 -DXPLM301=1 -DXPLM303=1 -DXPLM400=1 \
            -I$(XREAL_DIR)/include \
            -I$(TIR5_DIR)/include \
            -isystem $(XPSDK_DIR)/CHeaders/XPLM \
            -isystem $(XPSDK_DIR)/CHeaders/Widgets

LDFLAGS  := -arch arm64 -dynamiclib \
            -install_name @loader_path/$(PLUGIN_NAME).xpl \
            -Wl,-dead_strip \
            -Wl,-exported_symbol,_XPluginStart \
            -Wl,-exported_symbol,_XPluginStop \
            -Wl,-exported_symbol,_XPluginEnable \
            -Wl,-exported_symbol,_XPluginDisable \
            -Wl,-exported_symbol,_XPluginReceiveMessage \
            -F$(XPSDK_DIR)/Libraries/Mac \
            -framework XPLM -framework XPWidgets \
            -framework IOKit -framework CoreFoundation -framework Security -lobjc

SRCS     := src/p3p_tracker.cpp src/curves.cpp src/tracking_manager.cpp src/plugin.cpp
OBJS     := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(SRCS))
HEADERS  := include/xbx_headtrack/math3d.hpp include/xbx_headtrack/p3p_tracker.hpp include/xbx_headtrack/curves.hpp include/xbx_headtrack/tracking_manager.hpp

.PHONY: all drivers test package clean inspect install

all: $(OUT_XPL)

drivers:
	@$(MAKE) -C $(XREAL_DIR) build/libxreal_xbx.a
	@$(MAKE) -C $(TIR5_DIR) build/libtrackir5.a

$(XREAL_LIB):
	@$(MAKE) -C $(XREAL_DIR) build/libxreal_xbx.a

$(TIR5_LIB):
	@$(MAKE) -C $(TIR5_DIR) build/libtrackir5.a

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR) $(BUNDLE_DIR)/mac_x64

$(BUILD_DIR)/%.o: src/%.cpp $(HEADERS) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OUT_XPL): $(OBJS) $(XREAL_LIB) $(TIR5_LIB) | $(BUILD_DIR)
	$(CXX) $(LDFLAGS) -o $@ $(OBJS) $(XREAL_LIB) $(TIR5_LIB) $(LIBUSB_A)
	codesign --force --sign - $@

$(TEST_BIN): tests/test_headtrack_math.cpp $(BUILD_DIR)/p3p_tracker.o $(BUILD_DIR)/curves.o | $(BUILD_DIR)
	$(CXX) $(COMMON_FLAGS) tests/test_headtrack_math.cpp $(BUILD_DIR)/p3p_tracker.o $(BUILD_DIR)/curves.o -o $@

test: $(TEST_BIN)
	./$(TEST_BIN)

inspect: $(OUT_XPL)
	@echo "=== file ==="
	@file $(OUT_XPL)
	@echo "=== lipo -info ==="
	@lipo -info $(OUT_XPL)
	@echo "=== otool -L ==="
	@otool -L $(OUT_XPL)
	@echo "=== exported symbols (nm -gU) ==="
	@nm -gU $(OUT_XPL)
	@echo "=== codesign -dv ==="
	@codesign -dv --verbose=2 $(OUT_XPL) 2>&1

install: $(OUT_XPL)
	@XP_DIR="$(XPLANE_DIR)"; \
	if [ -z "$$XP_DIR" ] && [ -f "$$HOME/Library/Preferences/x-plane_install_12.txt" ]; then \
		XP_DIR="$$(head -n 1 "$$HOME/Library/Preferences/x-plane_install_12.txt" | tr -d '\r\n')"; \
	fi; \
	if [ -z "$$XP_DIR" ] || [ ! -d "$$XP_DIR/Resources/plugins" ]; then \
		echo "ERROR: X-Plane 12 directory not found (checked: '$$XP_DIR')."; \
		echo "Mount your X-Plane 12 drive or pass: make install XPLANE_DIR='/path/to/X-Plane 12'"; \
		exit 1; \
	fi; \
	DEST="$$XP_DIR/Resources/plugins/$(PLUGIN_NAME)"; \
	echo "Installing $(BUNDLE_DIR) -> $$DEST"; \
	rm -rf "$$DEST"; \
	cp -R "$(BUNDLE_DIR)" "$$DEST"; \
	xattr -cr "$$DEST" 2>/dev/null || true; \
	echo "Installed successfully: $$DEST/mac_x64/$(PLUGIN_NAME).xpl"

clean:
	rm -rf $(BUILD_DIR)

package: $(OUT_XPL)
	@mkdir -p dist
	@rm -f dist/xbx-xplane12-macos-arm64.zip
	@STAGE=$$(mktemp -d); \
	cp -R $(BUNDLE_DIR) "$$STAGE/"; \
	cp README.md LICENSE "$$STAGE/"; \
	(cd "$$STAGE" && zip -rq "$(CURDIR)/dist/xbx-xplane12-macos-arm64.zip" $(PLUGIN_NAME) README.md LICENSE); \
	rm -rf "$$STAGE"
	@ls -lh dist/
