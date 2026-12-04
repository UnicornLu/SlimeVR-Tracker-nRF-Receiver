/*
 * Minimal stand-in for <zephyr/device.h> for the host simulator.
 * The only property antenna_div.c needs is that the antdiv node exists and
 * carries an ant-sel-gpios phandle, i.e. the GPIO code path is compiled in.
 */
#ifndef ANTDIV_STUB_DEVICE_H_
#define ANTDIV_STUB_DEVICE_H_

#define DT_NODELABEL(label) 0
#define DT_NODE_EXISTS(node_id) 1
#define DT_NODE_HAS_PROP(node_id, prop) 1

#endif /* ANTDIV_STUB_DEVICE_H_ */
