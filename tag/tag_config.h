/**
 * @file    tag_config.h
 * @brief   Tag-specific compile-time configuration.
 *
 * All shared UWB and topology settings live in shared/shared_config.h.
 * This file only carries parameters that are unique to tag firmware builds.
 */

#ifndef TAG_CONFIG_H
#define TAG_CONFIG_H

/** Heartbeat interval for the tag's periodic status print (milliseconds). */
#define TAG_HEARTBEAT_MS  500

#endif /* TAG_CONFIG_H */
