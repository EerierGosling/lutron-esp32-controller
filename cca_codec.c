/*
 * The Lutron CCA codec, built straight from the lutron-flipper submodule.
 *
 * Arduino compiles every .c file in the sketch folder and in src/, but nothing in other
 * subfolders. The submodule lives in lutron-flipper/ so that its Flipper-only files
 * (lutron_controller.c, cca_radio.c) are not compiled; this file pulls in just the codec.
 *
 * To update to the latest lutron-flipper:  git submodule update --remote lutron-flipper
 */
#include "lutron-flipper/cca_codec.c"
