float32 min_cell_width
float32 min_log_odds
float32 max_log_odds

# All blocks that exist in the map, including those that aren't in this message
# Subscribers use this to remove blocks that no longer exist.
Index3D[] allocated_block_indices

HashedBlock[] blocks
