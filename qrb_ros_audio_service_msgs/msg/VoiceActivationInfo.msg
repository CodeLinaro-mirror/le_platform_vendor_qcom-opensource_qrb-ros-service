# soundmodel file
string sound_model_file
# sound model type: true is 'udk' type
bool user_defined_model
# number of phrasess
uint32 num_phrases
# phrase data in hex
string phrase_hex_data
# stage2 config in hex
string second_stage_conf
# user data in hex
string user_hex_data
# stream sample rate
uint32 sample_rate
# stream channel
uint32 channels
# opaque enable
bool opaque_enabled
# look ahead buffer (LAB)
bool lab_enabled
uint32 lab_duration
# pre roll duration
uint32 pre_roll_duration
# history bufferduration
uint32 history_buffer_duration
# vendor uuid for the session
string vendor_uuid
# if not null, server use 'publish_topic_name' to publish events.
string publish_topic_name
