# zonal_rl_rrt/utils/zone_partitioning.py

import numpy as np
from itertools import product

def collect_medians_of_splits(data, depth=2):
    """
    Recursively split space and collect median values along alternating axes.
    """
    medians = []

    def split(data, d, axis=0):
        if d == 0 or len(data) == 0:
            return
        sorted_data = data[data[:, axis].argsort()]
        median_val = np.median(sorted_data[:, axis])
        medians.append((axis, median_val))
        left = sorted_data[sorted_data[:, axis] <= median_val]
        right = sorted_data[sorted_data[:, axis] > median_val]
        split(left, d-1, 1 - axis)
        split(right, d-1, 1 - axis)

    split(data, depth)
    return medians

def detect_zone(point, medians, depth=2):
    """
    Determine zone index for a given point based on the list of medians.
    """
    index = 0
    for d in range(depth):
        axis, median = medians[d]
        if point[axis] > median:
            index |= (1 << (depth - 1 - d))
    return index

# def creat_zones(medians, depth=2):
#     """
#     Generate the list of all zones based on the medians and return their bounds.
#     """
#     num_zones = 2 ** depth
#     zones = []

#     # Start with full space
#     def get_bounds(depth):
#         return [(0, 200), (0, 200)]  # Assuming space is 200x200

#     def recursive_zone(bounds, d, path):
#         if d == len(medians):
#             zones.append((path.copy(), bounds.copy()))
#             return
#         axis, median = medians[d]
#         lower_bounds = bounds.copy()
#         upper_bounds = bounds.copy()
#         lower_bounds[axis] = (bounds[axis][0], median)
#         upper_bounds[axis] = (median, bounds[axis][1])
#         recursive_zone(lower_bounds, d + 1, path + [0])
#         recursive_zone(upper_bounds, d + 1, path + [1])

#     recursive_zone(get_bounds(depth), 0, [])
#     return zones, [tuple(p[0] << (depth - 1 - i) for i, p in enumerate(z[0])) for z in zones]



def create_zones(medians,depth):
    if depth == 2:
        Z0=[0,0,medians[0],medians[1]] #[x0, y0, x1, y1]
        Z1=[0,medians[1],medians[0],200] 
        Z2=[medians[0],0,200,medians[2]]
        Z3=[medians[0],medians[2],200,200]
        zones = [Z0, Z1, Z2, Z3]
        Map = np.ones((2**depth, 1))
        return Map, zones
    
    if depth == 3:
        Z0=[0,0,medians[2],medians[1]]
        Z1=[0,medians[1],medians[3],200]
        Z2=[medians[2],0,medians[0],medians[1]]
        Z3=[medians[3],medians[1],medians[0],200]
        Z4=[medians[0],0,medians[5],medians[4]]
        Z5=[medians[0],medians[4],medians[6],200]
        Z6=[medians[5],0,200,medians[4]]
        Z7=[medians[6],medians[4],200,200]
        zones = [Z0, Z1, Z2, Z3, Z4, Z5, Z6, Z7]
        Map = np.ones((2**depth, 1))
        return Map, zones
    
    if depth == 4:
        Z0=[0,0,medians[2],medians[3]]
        Z1=[0,medians[3],medians[2],medians[1]]
        Z2=[0,medians[1],medians[5],medians[6]]
        Z3=[0,medians[6],medians[5],200]
        Z4=[medians[2],0,medians[0],medians[4]]
        Z5=[medians[2],0,medians[0],medians[1]]
        Z6=[medians[5],medians[1],medians[0],medians[7]]
        Z7=[medians[5],medians[7],medians[0],200]
        Z8=[medians[0],0,medians[9],medians[10]]
        Z9=[medians[0],medians[10],medians[9],medians[8]]
        Z10=[medians[0],medians[8],medians[12],medians[13]]
        Z11=[medians[0],medians[13],medians[12],200]
        Z12=[medians[9],0,200,medians[11]]
        Z13=[medians[9],medians[11],200,medians[8]]
        Z14=[medians[12],medians[8],200,medians[14]]
        Z15=[medians[12],medians[14],200,200]
        zones = [Z0, Z1, Z2, Z3, Z4, Z5, Z6, Z7,Z8,Z9,Z10,Z11,Z12,Z13,Z14,Z15]
        Map = np.ones((2**depth, 1))
        return Map, zones





# def get_adjacency_matrix(zones, depth=2):
#     """
#     Create adjacency matrix based on shared boundaries of zone bounds.
#     """
#     num_zones = len(zones)
#     adj_matrix = np.zeros((num_zones, num_zones))

#     def is_adjacent(bounds1, bounds2):
#         count = 0
#         for (a1, b1), (a2, b2) in zip(bounds1, bounds2):
#             if b1 == a2 or b2 == a1:
#                 count += 1
#             elif not (b1 <= a2 or b2 <= a1):
#                 continue
#             else:
#                 return False
#         return count == 1

#     for i in range(num_zones):
#         for j in range(i + 1, num_zones):
#             if is_adjacent(zones[i][1], zones[j][1]):
#                 adj_matrix[i][j] = adj_matrix[j][i] = 1

#     return adj_matrix





def get_adjacency_matrix(zones,depth):

    if depth == 2:
        Z0, Z1, Z2, Z3 = zones
        #Actions
        adjacency_matrix = np.zeros((4,4))
        adjacency_matrix[0,1]=1
        adjacency_matrix[1,0]=1
        adjacency_matrix[2,3]=1
        adjacency_matrix[3,2]=1
        adjacency_matrix[0,2]=1
        adjacency_matrix[2,0]=1
        adjacency_matrix[1,3]=1
        adjacency_matrix[3,1]=1
        if Z1[1]>Z3[1]:
            adjacency_matrix[0,3]=1
            adjacency_matrix[3,0]=1
        else:
            adjacency_matrix[1,2]=1
            adjacency_matrix[2,1]=1
        #print(adjacency_matrix)
        return adjacency_matrix

    elif depth == 3:
        Z0, Z1, Z2, Z3, Z4, Z5, Z6, Z7 = zones
        #Actions
        adjacency_matrix = np.zeros((8,8))
        for i in range(6):
            adjacency_matrix[i,i+2]=1
            adjacency_matrix[i+2,i]=1
        for i in range(0,7,2):
            adjacency_matrix[i,i+1]=1
            adjacency_matrix[i+1,i]=1
        
        if Z3[0] < Z0[2]:
            adjacency_matrix[0,3]=1
            adjacency_matrix[3,0]=1
        else:
            adjacency_matrix[1,2]=1
            adjacency_matrix[2,1]=1
        
        if Z7[0] < Z4[2]:
            adjacency_matrix[4,7]=1
            adjacency_matrix[7,4]=1
        else:
            adjacency_matrix[5,6]=1
            adjacency_matrix[6,5]=1
   
        if Z3[1] < Z4[3]:
            adjacency_matrix[3,4]=1
            adjacency_matrix[4,3]=1
        else:
            adjacency_matrix[2,5]=1
            adjacency_matrix[5,2]=1

        #print(adjacency_matrix)
        return adjacency_matrix
    
    elif depth == 4:
        Z0, Z1, Z2, Z3, Z4, Z5, Z6, Z7, Z8,Z9,Z10,Z11,Z12,Z13,Z14,Z15 = zones
        #Actions
        adjacency_matrix = np.zeros((16,16))
        for i in range(12):
            adjacency_matrix[i,i+4]=1
            adjacency_matrix[i+4,i]=1
        for i in range(0,16,4):
            adjacency_matrix[i,i+1]=1
            adjacency_matrix[i+1,i]=1

            adjacency_matrix[i+1,i+2]=1
            adjacency_matrix[i+2,i+1]=1

            adjacency_matrix[i+2,i+3]=1
            adjacency_matrix[i+3,i+2]=1
    #############  Left  ################
        if Z5[1] < Z1[1]:
            adjacency_matrix[0,5]=1
            adjacency_matrix[5,0]=1
        else:
            adjacency_matrix[1,4]=1
            adjacency_matrix[4,1]=1
        if Z7[1] < Z3[1]:
            adjacency_matrix[2,7]=1
            adjacency_matrix[7,2]=1
        else:
            adjacency_matrix[3,6]=1
            adjacency_matrix[6,3]=1
        if Z6[0] < Z5[0]:
            adjacency_matrix[1,6]=1
            adjacency_matrix[6,1]=1
        else:
            adjacency_matrix[2,5]=1
            adjacency_matrix[5,2]=1
    ############ Right ###################
        if Z13[1] < Z9[1]:
            adjacency_matrix[8,13]=1
            adjacency_matrix[13,8]=1
        else:
            adjacency_matrix[9,12]=1
            adjacency_matrix[12,9]=1
        if Z15[1] < Z11[1]:
            adjacency_matrix[10,15]=1
            adjacency_matrix[15,10]=1
        else:
            adjacency_matrix[11,14]=1
            adjacency_matrix[14,11]=1
        if Z14[0] < Z13[0]:
            adjacency_matrix[9,14]=1
            adjacency_matrix[14,9]=1
        else:
            adjacency_matrix[10,13]=1
            adjacency_matrix[13,10]=1
    ############  L|R  ###################
        if Z4[3] < Z9[1]:
            adjacency_matrix[8,5]=1
            adjacency_matrix[5,8]=1
        else:
            adjacency_matrix[9,4]=1
            adjacency_matrix[4,9]=1
        if Z5[3] < Z10[1]:
            adjacency_matrix[6,9]=1
            adjacency_matrix[9,6]=1
        else:
            adjacency_matrix[5,10]=1
            adjacency_matrix[10,5]=1
        if Z6[3] < Z11[1]:
            adjacency_matrix[7,10]=1
            adjacency_matrix[10,7]=1
        else:
            adjacency_matrix[6,11]=1
            adjacency_matrix[11,6]=1
        # print(adjacency_matrix)
        return adjacency_matrix

    # elif depth == 5:
    #     num_zones = 2**depth
    #     adjacency_matrix = np.zeros((num_zones, num_zones))
        
    #     # Helper function to check if two zones are adjacent
    #     def are_zones_adjacent(zone1, zone2):
    #         # Check if zones share a vertical border
    #         vertical_adjacent = (
    #             abs(zone1[2] - zone2[0]) < 1e-6 or 
    #             abs(zone1[0] - zone2[2]) < 1e-6
    #         ) and (
    #             max(zone1[1], zone2[1]) < min(zone1[3], zone2[3])
    #         )
            
    #         # Check if zones share a horizontal border
    #         horizontal_adjacent = (
    #             abs(zone1[3] - zone2[1]) < 1e-6 or 
    #             abs(zone1[1] - zone2[3]) < 1e-6
    #         ) and (
    #             max(zone1[0], zone2[0]) < min(zone1[2], zone2[2])
    #         )
            
    #         return vertical_adjacent or horizontal_adjacent

    #     # Build adjacency matrix
    #     for i in range(num_zones):
    #         for j in range(num_zones):
    #             if i != j and are_zones_adjacent(zones[i], zones[j]):
    #                 if i == 15 and j == 31:
    #                     print("thses are adjacent")
    #                 adjacency_matrix[i,j] = 1
    #                 adjacency_matrix[j,i] = 1

    #     return adjacency_matrix
    elif depth == 5:
        Z0, Z1, Z2, Z3, Z4, Z5, Z6, Z7, Z8, Z9, Z10, Z11, Z12, Z13, Z14, Z15, Z16, Z17, Z18, Z19, Z20, Z21, Z22, Z23, Z24, Z25,Z26,Z27,Z28,Z29,Z30,Z31 = zones
        
        #Actions
        adjacency_matrix = np.zeros((32,32))
        for i in range(27):
            adjacency_matrix[i,i+4]=1
            adjacency_matrix[i+4,i]=1
        for i in range(0,32,4):
            adjacency_matrix[i,i+1]=1
            adjacency_matrix[i+1,i]=1

            adjacency_matrix[i+1,i+2]=1
            adjacency_matrix[i+2,i+1]=1

            adjacency_matrix[i+2,i+3]=1
            adjacency_matrix[i+3,i+2]=1
    #############  Left  ################
        if Z5[1] < Z1[1]:
            adjacency_matrix[0,5]=1
            adjacency_matrix[5,0]=1
        else:
            adjacency_matrix[1,4]=1
            adjacency_matrix[4,1]=1
        if Z7[1] < Z3[1]:
            adjacency_matrix[2,7]=1
            adjacency_matrix[7,2]=1
        else:
            adjacency_matrix[3,6]=1
            adjacency_matrix[6,3]=1
        if Z6[0] < Z5[0]:
            adjacency_matrix[1,6]=1
            adjacency_matrix[6,1]=1
        else:
            adjacency_matrix[2,5]=1
            adjacency_matrix[5,2]=1
    ############ Right ###################
        if Z13[1] < Z9[1]:
            adjacency_matrix[8,13]=1
            adjacency_matrix[13,8]=1
        else:
            adjacency_matrix[9,12]=1
            adjacency_matrix[12,9]=1
        if Z15[1] < Z11[1]:
            adjacency_matrix[10,15]=1
            adjacency_matrix[15,10]=1
        else:
            adjacency_matrix[11,14]=1
            adjacency_matrix[14,11]=1
        if Z14[0] < Z13[0]:
            adjacency_matrix[9,14]=1
            adjacency_matrix[14,9]=1
        else:
            adjacency_matrix[10,13]=1
            adjacency_matrix[13,10]=1
    ############  L|R  ###################
        if Z4[3] < Z9[1]:
            adjacency_matrix[8,5]=1
            adjacency_matrix[5,8]=1
        else:
            adjacency_matrix[9,4]=1
            adjacency_matrix[4,9]=1
        if Z5[3] < Z10[1]:
            adjacency_matrix[6,9]=1
            adjacency_matrix[9,6]=1
        else:
            adjacency_matrix[5,10]=1
            adjacency_matrix[10,5]=1
        if Z6[3] < Z11[1]:
            adjacency_matrix[7,10]=1
            adjacency_matrix[10,7]=1
        else:
            adjacency_matrix[6,11]=1
            adjacency_matrix[11,6]=1
    


        #############  Left  ################
        if Z17[1] < Z13[1]:
            adjacency_matrix[0,5]=1
            adjacency_matrix[5,0]=1
        else:
            adjacency_matrix[1,4]=1
            adjacency_matrix[4,1]=1
        if Z19[1] < Z15[1]:
            adjacency_matrix[2,7]=1
            adjacency_matrix[7,2]=1
        else:
            adjacency_matrix[3,6]=1
            adjacency_matrix[6,3]=1
        if Z18[0] < Z17[0]:
            adjacency_matrix[1,6]=1
            adjacency_matrix[6,1]=1
        else:
            adjacency_matrix[2,5]=1
            adjacency_matrix[5,2]=1
    ############ Right ###################
        if Z25[1] < Z21[1]:
            adjacency_matrix[8,13]=1
            adjacency_matrix[13,8]=1
        else:
            adjacency_matrix[9,12]=1
            adjacency_matrix[12,9]=1
        if Z27[1] < Z23[1]:
            adjacency_matrix[10,15]=1
            adjacency_matrix[15,10]=1
        else:
            adjacency_matrix[11,14]=1
            adjacency_matrix[14,11]=1
        if Z26[0] < Z25[0]:
            adjacency_matrix[9,14]=1
            adjacency_matrix[14,9]=1
        else:
            adjacency_matrix[10,13]=1
            adjacency_matrix[13,10]=1
    ############  L|R  ###################
        if Z16[3] < Z21[1]:
            adjacency_matrix[8,5]=1
            adjacency_matrix[5,8]=1
        else:
            adjacency_matrix[9,4]=1
            adjacency_matrix[4,9]=1
        if Z17[3] < Z22[1]:
            adjacency_matrix[6,9]=1
            adjacency_matrix[9,6]=1
        else:
            adjacency_matrix[5,10]=1
            adjacency_matrix[10,5]=1
        if Z18[3] < Z23[1]:
            adjacency_matrix[7,10]=1
            adjacency_matrix[10,7]=1
        else:
            adjacency_matrix[6,11]=1
            adjacency_matrix[11,6]=1
        
#######################################
        if Z24[3] < Z29[1]:
            adjacency_matrix[8,5]=1
            adjacency_matrix[5,8]=1
        else:
            adjacency_matrix[9,4]=1
            adjacency_matrix[4,9]=1
        if Z25[3] < Z30[1]:
            adjacency_matrix[6,9]=1
            adjacency_matrix[9,6]=1
        else:
            adjacency_matrix[5,10]=1
            adjacency_matrix[10,5]=1
        if Z26[3] < Z31[1]:
            adjacency_matrix[7,10]=1
            adjacency_matrix[10,7]=1
        else:
            adjacency_matrix[6,11]=1
            adjacency_matrix[11,6]=1

        # print(adjacency_matrix)
        return adjacency_matrix




        

def ZoneConnectivity(zones, data, adj_matrix, gammaC=1):
    """
    Modify adjacency matrix based on point connectivity between zones.
    """
    zone_data = [[] for _ in zones]
    for point in data:
        z = detect_zone(point, collect_medians_of_splits(data, depth=len(zones[0][0])), depth=len(zones[0][0]))
        if z < len(zone_data):
            zone_data[z].append(point)

    for i, j in product(range(len(zones)), repeat=2):
        if i != j and adj_matrix[i][j] == 1:
            if len(zone_data[i]) == 0 or len(zone_data[j]) == 0:
                adj_matrix[i][j] = adj_matrix[j][i] = 0
    return adj_matrix

def get_DZ(data, medians, zones, depth=2, normalized=True):
    """
    Compute density for each zone.
    """
    num_zones = len(zones)
    densities = np.zeros(num_zones)
    for point in data:
        z = detect_zone(point, medians, depth)
        densities[z] += 1

    if normalized and np.max(densities) > 0:
        densities = densities / np.max(densities)
    return densities

def distances(zones, goal, normalized=True):
    """
    Compute Euclidean distance from zone center to goal.
    """
    dists = []
    for _, bounds in zones:
        center = [(b[0] + b[1]) / 2 for b in bounds]
        dists.append(np.linalg.norm(np.array(center) - np.array(goal)))
    if normalized:
        dists = dists / max(dists)
    return dists

def setReward(adj_matrix, densities, distances, depth=2):
    """
    Combine adjacency, densities, distances into rewards for Q-learning.
    """
    AllStateActions = []
    for s in range(len(adj_matrix)):
        for a in range(len(adj_matrix[s])):
            if adj_matrix[s][a] == 1:
                reward = -1e3 * densities[a] - 1e1 * distances[a]
                AllStateActions.append((s, a, reward))
    return AllStateActions




def is_accessible(zone_i, zone_j, obstacles, gamma_C, delta=1):
    """
    Determines if two zones are accessible to each other.
    """
    
    # Determine the common border and get the obstacle points along it
    if is_vertical_border(zone_i, zone_j):
    #    print("vertical")
        common_border = [(x, y) for x, y in obstacles if is_within_vertical_border(zone_i, zone_j, x, y, delta)]
        common_border.sort(key=lambda p: p[1])  # Sort by y-coordinate
    else:
    #    print("horizontal")
        common_border = [(x, y) for x, y in obstacles if is_within_horizontal_border(zone_i, zone_j, x, y, delta)]
        common_border.sort(key=lambda p: p[0])  # Sort by x-coordinate
    #print(len(common_border))
    if len(common_border) <3:
    #    print("None")
        return True
    # Check maximum gap between obstacles on the common border
    max_gap = 0
    for k in range(len(common_border) - 1):
        gap = np.linalg.norm(np.array(common_border[k]) - np.array(common_border[k + 1]))
        #print("gap",gap)
        if gap > max_gap:
            max_gap = gap
    #print(f"the maximum gap is {max_gap}")
    return max_gap >= gamma_C
        
def has_common_border(zone_i, zone_j):
    """
    Checks if two zones have a common border.
    """
    return (zone_i[2] == zone_j[0] or zone_i[0] == zone_j[2] or
            zone_i[3] == zone_j[1] or zone_i[1] == zone_j[3])

def is_vertical_border(zone_i, zone_j):
    """
    Checks if the common border between two zones is vertical.
    """
    return zone_i[2] == zone_j[0] or zone_i[0] == zone_j[2]


def is_within_vertical_border(zone_i, zone_j, x, y, delta):
    """
    Checks if a point is within the vertical common border of two zones.
    """
    common_x_border = zone_i[2] if zone_i[2] == zone_j[0] else zone_i[0]
    return (common_x_border - delta <= x <= common_x_border + delta and
            min(zone_i[1], zone_j[1]) <= y <= max(zone_i[3], zone_j[3]))


def is_within_horizontal_border(zone_i, zone_j, x, y, delta):
    """
    Checks if a point is within the horizontal common border of two zones.
    """
    common_y_border = zone_i[3] if zone_i[3] == zone_j[1] else zone_i[1]
    # print("zone_i",zone_i)
    # print("common_y_border",common_y_border)
    # print("delta",delta)
    return (common_y_border - delta <= y <= common_y_border + delta and
            (min(zone_i[0], zone_j[0]) <= x <= max(zone_i[2], zone_j[2])))


