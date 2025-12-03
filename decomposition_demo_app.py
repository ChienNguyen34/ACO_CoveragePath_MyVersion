"""
Decomposition & Clustering Demo - Interactive Visualization

Streamlit app demonstrating Stage 2 (Field Decomposition & Track Clustering)
with step-by-step visualization of:
1. Boustrophedon decomposition
2. Critical points & slice lines
3. Track subdivision
4. Track clustering into blocks
"""

import streamlit as st
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Polygon as MPLPolygon
from shapely.geometry import Polygon
import numpy as np
from pathlib import Path

from src.data import FieldParameters, create_field_with_rectangular_obstacles, create_rectangular_field
from src.geometry import generate_field_headland, generate_parallel_tracks
from src.obstacles.classifier import classify_all_obstacles, get_type_d_obstacles
from src.decomposition import boustrophedon_decomposition, merge_blocks_by_criteria, cluster_tracks_into_blocks

# Configure page
st.set_page_config(
    page_title="Decomposition & Clustering Demo",
    page_icon="🔷",
    layout="wide",
    initial_sidebar_state="expanded"
)

# Custom CSS
st.markdown("""
<style>
    .main-header {
        font-size: 2.5rem;
        font-weight: bold;
        color: #2E7D32;
        margin-bottom: 1rem;
    }
    .step-header {
        font-size: 1.5rem;
        font-weight: bold;
        color: #1976D2;
        margin-top: 1.5rem;
        margin-bottom: 0.5rem;
    }
</style>
""", unsafe_allow_html=True)

# Sidebar
with st.sidebar:
    st.title("🔷 Decomposition Demo")
    st.markdown("---")
    
    st.markdown("### Stage 2 Components")
    st.markdown("""
    **1. Boustrophedon Decomposition**
    - Critical points detection
    - Slice line sweeping
    - Obstacle-free cell creation
    
    **2. Track Clustering**
    - Track subdivision at boundaries
    - Assignment to blocks
    """)
    
    st.markdown("---")
    
    st.markdown("### Scenario Selection")
    
    scenario = st.selectbox(
        "Choose Scenario",
        ["Small Field", "Medium Field", "Large Field"],
        index=0
    )
    
    st.markdown("---")
    
    st.markdown("### Parameters (Override)")
    
    use_custom = st.checkbox("Use Custom Parameters", value=False)
    
    if use_custom:
        operating_width = st.slider("Operating Width (m)", 3.0, 8.0, 5.0, 0.5)
        driving_direction = st.slider("Driving Direction (°)", 0, 90, 0, 15)
    else:
        operating_width = None
        driving_direction = None
    
    st.markdown("---")
    st.caption("© 2025 Decomposition Demo")

# Main content
st.markdown('<p class="main-header">🔷 Field Decomposition & Track Clustering Visualization</p>', unsafe_allow_html=True)

st.markdown("""
This interactive demo visualizes **Stage 2** of the coverage path planning algorithm, showing:
- How the field is decomposed into obstacle-free blocks
- How critical points are identified at obstacle vertices
- How tracks are subdivided and clustered into blocks
""")

# Generate field and obstacles from scenario
@st.cache_data
def load_scenario_field(scenario_name):
    """Load field from scenario JSON file."""
    import json
    
    scenario_map = {
        "Small Field": "small_field.json",
        "Medium Field": "medium_field.json",
        "Large Field": "large_field.json"
    }
    
    scenario_path = Path("scenarios") / scenario_map[scenario_name]
    
    with open(scenario_path, 'r') as f:
        data = json.load(f)
    
    field_config = data['field']
    obstacles = []
    
    for obs in field_config['obstacles']:
        if obs.get('type') == 'polygon':
            # Polygon obstacle
            obstacles.append(obs['points'])
        else:
            # Rectangle obstacle
            x, y, w, h = obs['x'], obs['y'], obs['width'], obs['height']
            obstacles.append([(x, y), (x+w, y), (x+w, y+h), (x, y+h)])
    
    field = create_rectangular_field(
        field_config['width'],
        field_config['height'],
        obstacles,
        name=data['name']
    )
    
    params_data = data['parameters']
    
    return field, params_data

field, scenario_params = load_scenario_field(scenario)

# Use custom parameters if enabled, otherwise use scenario defaults
if use_custom:
    if operating_width is None:
        operating_width = scenario_params['operating_width']
    if driving_direction is None:
        driving_direction = scenario_params['driving_direction']
else:
    operating_width = scenario_params['operating_width']
    driving_direction = scenario_params['driving_direction']

# Stage 1: Generate headland and tracks
params = FieldParameters(
    operating_width=operating_width,
    turning_radius=3.0,
    num_headland_passes=1,
    driving_direction=driving_direction,
    obstacle_threshold=5.0
)

headland_result = generate_field_headland(
    field.boundary_polygon,
    params.turning_radius,
    params.num_headland_passes
)

inner_boundary = headland_result.inner_boundary if headland_result else field.boundary_polygon

# Classify obstacles
obstacle_classification = classify_all_obstacles(
    field.obstacles,  # Already list of coordinates
    inner_boundary,
    params.driving_direction,
    params.operating_width,
    params.obstacle_threshold
)

type_d_obstacles = get_type_d_obstacles(obstacle_classification)

# Convert to Shapely Polygons for decomposition
type_d_polygons = [obs.polygon for obs in type_d_obstacles]

# Generate tracks
global_tracks = generate_parallel_tracks(
    inner_boundary,
    params.driving_direction,
    params.operating_width
)

# Stage 2: Decomposition
preliminary_blocks = boustrophedon_decomposition(
    inner_boundary,
    type_d_polygons,
    params.driving_direction
)

blocks = merge_blocks_by_criteria(preliminary_blocks, params.operating_width)

# Clustering
blocks_with_tracks = cluster_tracks_into_blocks(
    global_tracks,
    blocks,
    type_d_polygons
)

# Create tabs for different visualizations
tab1, tab2, tab3, tab4 = st.tabs([
    "1️⃣ Critical Points & Slices",
    "2️⃣ Boustrophedon Decomposition", 
    "3️⃣ Track Subdivision",
    "4️⃣ Final Clustering"
])

# TAB 1: Critical Points & Slices
with tab1:
    st.markdown('<p class="step-header">Step 1: Critical Points & Slice Lines</p>', unsafe_allow_html=True)
    
    st.markdown("""
    **Algorithm:**
    1. Rotate field to align with driving direction
    2. Find critical points at obstacle vertices (x-coordinates)
    3. Create vertical slice lines at each critical point
    4. These slices divide the field into strips
    """)
    
    fig, ax = plt.subplots(figsize=(7, 4))
    
    # Draw field boundary
    field_x, field_y = field.boundary_polygon.exterior.xy
    ax.plot(field_x, field_y, 'k-', linewidth=2, label='Field Boundary')
    
    # Draw inner boundary
    inner_x, inner_y = inner_boundary.exterior.xy
    ax.plot(inner_x, inner_y, 'b--', linewidth=1.5, label='Inner Boundary', alpha=0.7)
    
    # Draw obstacles
    for obs_coords in field.obstacles:
        obs_polygon = Polygon(obs_coords)
        obs_patch = MPLPolygon(obs_polygon.exterior.coords, 
                               facecolor='red', edgecolor='darkred', 
                               linewidth=2, alpha=0.3, label='Obstacle')
        ax.add_patch(obs_patch)
        
        # Mark vertices (critical points)
        for coord in obs_polygon.exterior.coords[:-1]:
            ax.plot(coord[0], coord[1], 'ro', markersize=6, markeredgecolor='darkred', 
                   markeredgewidth=1.5, label='Critical Point' if coord == obs_polygon.exterior.coords[0] else '')
    
    # Draw slice lines
    from src.decomposition.boustrophedon import find_critical_points, rotate_geometry
    
    rotation_angle = -driving_direction
    rotated_boundary = rotate_geometry(inner_boundary, rotation_angle)
    rotated_obstacles = [rotate_geometry(obs, rotation_angle) for obs in type_d_polygons]
    
    critical_points = find_critical_points(inner_boundary, type_d_polygons, driving_direction)
    
    bounds = rotated_boundary.bounds
    y_min_rot, y_max_rot = bounds[1], bounds[3]
    
    # Draw slice lines (need to rotate back)
    from shapely import affinity
    for i, x_crit in enumerate(critical_points):
        # Create vertical line in rotated space
        line_rot = [(x_crit, y_min_rot - 5), (x_crit, y_max_rot + 5)]
        
        # Rotate back to original orientation
        line_original = [
            affinity.rotate(
                __import__('shapely.geometry', fromlist=['Point']).Point(p), 
                driving_direction, 
                origin=(0, 0)
            ).coords[0]
            for p in line_rot
        ]
        
        ax.plot([line_original[0][0], line_original[1][0]], 
               [line_original[0][1], line_original[1][1]], 
               'g--', linewidth=1.5, alpha=0.6, label='Slice Line' if i == 0 else '')
    
    # Remove duplicate labels
    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    ax.legend(by_label.values(), by_label.keys(), loc='upper left', bbox_to_anchor=(1.02, 1), fontsize=7, framealpha=0.7)
    
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('X (m)', fontsize=12)
    ax.set_ylabel('Y (m)', fontsize=12)
    ax.set_title('Critical Points & Slice Lines', fontsize=14, fontweight='bold')
    
    st.pyplot(fig, use_container_width=False)
    
    # Download button
    from io import BytesIO
    buf = BytesIO()
    fig.savefig(buf, format='png', dpi=300, bbox_inches='tight')
    buf.seek(0)
    st.download_button(
        label="📥 Download High-Res Image",
        data=buf,
        file_name="critical_points_slices.png",
        mime="image/png"
    )
    
    plt.close()
    
    # Statistics
    col1, col2, col3 = st.columns(3)
    with col1:
        st.metric("Critical Points", len(critical_points))
    with col2:
        st.metric("Number of Slices", len(critical_points) - 1)
    with col3:
        st.metric("Type D Obstacles", len(type_d_polygons))

# TAB 2: Boustrophedon Decomposition
with tab2:
    st.markdown('<p class="step-header">Step 2: Boustrophedon Decomposition Result</p>', unsafe_allow_html=True)
    
    st.markdown("""
    **Algorithm:**
    1. For each slice between critical points
    2. Intersect with field boundary
    3. Subtract all Type D obstacles
    4. Result: Obstacle-free blocks (monotone polygons)
    """)
    
    fig, ax = plt.subplots(figsize=(7, 4))
    
    # Draw field boundary
    field_x, field_y = field.boundary_polygon.exterior.xy
    ax.plot(field_x, field_y, 'k-', linewidth=2, label='Field Boundary')
    
    # Draw blocks with different colors
    colors = plt.cm.Set3(np.linspace(0, 1, len(blocks)))
    
    for i, block in enumerate(blocks):
        block_patch = MPLPolygon(
            block.boundary,
            facecolor=colors[i],
            edgecolor='darkblue',
            linewidth=2,
            alpha=0.5,
            label=f'Block {block.block_id}'
        )
        ax.add_patch(block_patch)
        
        # Add block ID label
        centroid = block.polygon.centroid
        ax.text(centroid.x, centroid.y, f'B{block.block_id}', 
               fontsize=11, fontweight='bold', ha='center', va='center',
               color='darkblue')
    
    # Draw obstacles
    for obs_coords in field.obstacles:
        obs_polygon = Polygon(obs_coords)
        obs_patch = MPLPolygon(obs_polygon.exterior.coords, 
                               facecolor='none', edgecolor='red', 
                               linewidth=2, linestyle='--', alpha=0.8)
        ax.add_patch(obs_patch)
    
    ax.legend(loc='upper left', bbox_to_anchor=(1.02, 1), fontsize=7, ncol=1, framealpha=0.7)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('X (m)', fontsize=12)
    ax.set_ylabel('Y (m)', fontsize=12)
    ax.set_title('Obstacle-Free Blocks from Decomposition', fontsize=14, fontweight='bold')
    
    st.pyplot(fig, use_container_width=False)
    
    # Download button
    from io import BytesIO
    buf = BytesIO()
    fig.savefig(buf, format='png', dpi=300, bbox_inches='tight')
    buf.seek(0)
    st.download_button(
        label="📥 Download High-Res Image",
        data=buf,
        file_name="boustrophedon_decomposition.png",
        mime="image/png"
    )
    
    plt.close()
    
    # Statistics
    col1, col2, col3 = st.columns(3)
    with col1:
        st.metric("Number of Blocks", len(blocks))
    with col2:
        total_area = sum(b.area for b in blocks)
        st.metric("Total Block Area", f"{total_area:.1f} m²")
    with col3:
        avg_area = total_area / len(blocks) if blocks else 0
        st.metric("Avg Block Area", f"{avg_area:.1f} m²")

# TAB 3: Track Subdivision
with tab3:
    st.markdown('<p class="step-header">Step 3: Track Subdivision at Block Boundaries</p>', unsafe_allow_html=True)
    
    st.markdown("""
    **Algorithm:**
    1. Take global tracks (generated ignoring obstacles)
    2. Find intersection points with block boundaries
    3. Subdivide tracks at these intersection points
    4. Result: Track segments that respect block boundaries
    """)
    
    fig, ax = plt.subplots(figsize=(7, 4))
    
    # Draw blocks (lighter)
    colors = plt.cm.Set3(np.linspace(0, 1, len(blocks)))
    for i, block in enumerate(blocks):
        block_patch = MPLPolygon(
            block.boundary,
            facecolor=colors[i],
            edgecolor='darkblue',
            linewidth=1.5,
            alpha=0.3
        )
        ax.add_patch(block_patch)
    
    # Draw global tracks (before subdivision)
    for track in global_tracks:
        ax.plot([track.start[0], track.end[0]], 
               [track.start[1], track.end[1]], 
               'gray', linewidth=1, alpha=0.4, label='Original Track' if track == global_tracks[0] else '')
    
    # Draw subdivided tracks (after clustering)
    track_colors = plt.cm.tab20(np.linspace(0, 1, len(blocks)))
    
    for block_idx, block in enumerate(blocks_with_tracks):
        if not block.tracks:
            continue
        
        for track in block.tracks:
            ax.plot([track.start[0], track.end[0]], 
                   [track.start[1], track.end[1]], 
                   color=track_colors[block_idx], linewidth=2.5, 
                   label=f'Block {block.block_id} Tracks' if track == block.tracks[0] else '')
            
            # Mark subdivision points
            ax.plot(track.start[0], track.start[1], 'o', 
                   color=track_colors[block_idx], markersize=6)
            ax.plot(track.end[0], track.end[1], 's', 
                   color=track_colors[block_idx], markersize=6)
    
    # Draw obstacles
    for obs_coords in field.obstacles:
        obs_polygon = Polygon(obs_coords)
        obs_patch = MPLPolygon(obs_polygon.exterior.coords, 
                               facecolor='none', edgecolor='red', 
                               linewidth=2, linestyle='--', alpha=0.6)
        ax.add_patch(obs_patch)
    
    # Remove duplicate labels
    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    ax.legend(by_label.values(), by_label.keys(), loc='upper left', bbox_to_anchor=(1.02, 1), fontsize=7, ncol=1, framealpha=0.7)
    
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('X (m)', fontsize=12)
    ax.set_ylabel('Y (m)', fontsize=12)
    ax.set_title('Track Subdivision at Block Boundaries', fontsize=14, fontweight='bold')
    
    st.pyplot(fig, use_container_width=False)
    
    # Download button
    from io import BytesIO
    buf = BytesIO()
    fig.savefig(buf, format='png', dpi=300, bbox_inches='tight')
    buf.seek(0)
    st.download_button(
        label="📥 Download High-Res Image",
        data=buf,
        file_name="track_subdivision.png",
        mime="image/png"
    )
    
    plt.close()
    
    # Statistics
    col1, col2, col3 = st.columns(3)
    with col1:
        st.metric("Global Tracks", len(global_tracks))
    with col2:
        total_segments = sum(len(b.tracks) for b in blocks_with_tracks)
        st.metric("Track Segments", total_segments)
    with col3:
        st.metric("Subdivision Ratio", f"{total_segments/len(global_tracks):.2f}x" if global_tracks else "N/A")

# TAB 4: Final Clustering
with tab4:
    st.markdown('<p class="step-header">Step 4: Final Track Clustering into Blocks</p>', unsafe_allow_html=True)
    
    st.markdown("""
    **Algorithm:**
    1. Check if track segment midpoint is inside block
    2. Assign segment to the block containing its midpoint
    3. Each block now has its own set of tracks
    4. Ready for Stage 3 (ACO optimization)
    """)
    
    fig, ax = plt.subplots(figsize=(7, 4))
    
    # Draw each block with its tracks
    colors = plt.cm.Set3(np.linspace(0, 1, len(blocks)))
    track_colors = plt.cm.tab20(np.linspace(0, 1, len(blocks)))
    
    for i, block in enumerate(blocks_with_tracks):
        # Draw block
        block_patch = MPLPolygon(
            block.boundary,
            facecolor=colors[i],
            edgecolor='darkblue',
            linewidth=2,
            alpha=0.4
        )
        ax.add_patch(block_patch)
        
        # Add block ID
        centroid = block.polygon.centroid
        ax.text(centroid.x, centroid.y - 3, f'B{block.block_id}', 
               fontsize=11, fontweight='bold', ha='center',
               color='darkblue')
        
        # Draw tracks
        if block.tracks:
            for track in block.tracks:
                ax.plot([track.start[0], track.end[0]], 
                       [track.start[1], track.end[1]], 
                       color=track_colors[i], linewidth=3, alpha=0.8)
                
                # Mark midpoint
                mid = track.midpoint
                ax.plot(mid[0], mid[1], 'o', color=track_colors[i], 
                       markersize=8, markeredgecolor='black', markeredgewidth=1)
            
            # Track count
            ax.text(centroid.x, centroid.y + 2, f'{len(block.tracks)} tracks', 
                   fontsize=10, ha='center', style='italic',
                   bbox=dict(boxstyle='round,pad=0.3', facecolor='lightyellow', alpha=0.8))
    
    # Draw obstacles
    for obs_coords in field.obstacles:
        obs_polygon = Polygon(obs_coords)
        obs_patch = MPLPolygon(obs_polygon.exterior.coords, 
                               facecolor='red', edgecolor='darkred', 
                               linewidth=2, alpha=0.2)
        ax.add_patch(obs_patch)
    
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('X (m)', fontsize=12)
    ax.set_ylabel('Y (m)', fontsize=12)
    ax.set_title('Final Track Clustering - Ready for ACO Optimization', fontsize=14, fontweight='bold')
    
    st.pyplot(fig, use_container_width=False)
    
    # Download button
    from io import BytesIO
    buf = BytesIO()
    fig.savefig(buf, format='png', dpi=300, bbox_inches='tight')
    buf.seek(0)
    st.download_button(
        label="📥 Download High-Res Image",
        data=buf,
        file_name="final_clustering.png",
        mime="image/png"
    )
    
    plt.close()
    
    # Detailed statistics
    st.markdown("### 📊 Block Statistics")
    
    data = []
    for block in blocks_with_tracks:
        data.append({
            "Block ID": block.block_id,
            "Area (m²)": f"{block.area:.1f}",
            "Tracks": len(block.tracks),
            "Track Density": f"{len(block.tracks)/block.area:.3f}" if block.area > 0 else "N/A"
        })
    
    st.table(data)
    
    # Summary
    st.markdown("### ✅ Stage 2 Complete")
    st.success(f"""
    **Decomposition & Clustering Summary:**
    - ✅ Field decomposed into {len(blocks)} obstacle-free blocks
    - ✅ {len(global_tracks)} global tracks subdivided into {sum(len(b.tracks) for b in blocks_with_tracks)} segments
    - ✅ All track segments assigned to appropriate blocks
    - ✅ Ready for Stage 3: ACO path optimization
    """)

# Footer
st.markdown("---")
st.markdown("""
### 📚 Algorithm Reference

**Boustrophedon Cellular Decomposition:**
- Zhou, K., Jensen, A. L., Sørensen, C. G., Busato, P., & Bochtis, D. D. (2014). 
- *Agricultural operations planning in fields with multiple obstacle areas.*
- Computers and Electronics in Agriculture, 109, 12-22.
- Section 2.3: "Decomposition of field body" & "Clustering tracks into blocks"
""")
