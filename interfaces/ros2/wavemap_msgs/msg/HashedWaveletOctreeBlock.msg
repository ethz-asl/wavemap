Index3D block_index

# Average log odds of the block
float32 root_node_scale_coefficient

# The nodes of the block's octree, in depth-first order
# NOTE: We store each node field in its own array instead of using an array of
#       node messages, since arrays of floats and bytes can be copied at once.
# Node i has detail coefficients [7 * i, 7 * i + 7) and bit j of its bitset is
# set if its j-th child exists.
float32[] detail_coefficients
uint8[] allocated_children_bitsets
