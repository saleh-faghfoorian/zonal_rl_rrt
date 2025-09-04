# zonal_rl_rrt/utils/value_iteration.py

import numpy as np
import random



def environment(allstateActions,state,newstate, goal_zone):
    #print(2)
    if allstateActions[state,newstate] != -1000:
        if newstate == goal_zone:
            reward= +1000
        else:
            reward= allstateActions[state,newstate] -1e3
    else:
            reward= -1000
    return newstate,reward


def choose_random_index_non_zero(matrix):
    if all(element==0 for element in matrix):
        return 0
    else:
        non_zero_indices = np.where(matrix != 0)[0]
        random_index = np.random.choice(non_zero_indices)
        return random_index


def policyImprovementUsing(Q):
    numStates = int(len(Q))
    policy = np.zeros(numStates)
    for s in range(0,numStates):
        QQ = Q[s]
        mx = max(QQ)
        idx = [i if (QQ[i] == mx) else 0 for i in range(len(QQ))]
        idx_arr = np.array(idx)
        policy[s] = choose_random_index_non_zero(idx_arr)
    return policy


def get_final_policy(depth,Q,policy):
    numStates = 2**(depth)
    for s in range(0, numStates):
        QQ = Q[s]
        mx = max(QQ)
        idx = [i if (QQ[i] == mx) else 0 for i in range(len(QQ))]
        idx_arr = np.array(idx)
        policy[s] = choose_random_index_non_zero(idx_arr)
    return policy



def value_iteration(max_depth, episodes, alpha, gamma, epsilon, allStateActions, goal):
    num_states = 2**max_depth
    Q = np.zeros((num_states, num_states))
    policy = np.zeros(num_states)
    Reward=[]
    for i in range(num_states):
        policy[i] = random.randint(0, num_states-1)
    for episode in range(episodes):
        state = random.randint(0, num_states-1)
        Rwr=0
        while True:
            #print(1)
            rnd = random.random()
            if rnd > epsilon:
                A = int(policy[state])
            else:
                A = int(random.randint(0, num_states-1))
            newState, reward = environment(allStateActions, state, A, goal)
            Q[state, newState] = Q[state, newState]+ alpha*(reward + gamma*max(Q[newState]) - Q[state, newState])
            state = newState
            policy = policyImprovementUsing(Q)
            Rwr += reward
            if(newState==goal):
                break
        Reward +=[Rwr]
    return Q, get_final_policy(max_depth,Q,policy), Reward



def setReward(adjacency_matrix, DZ_normalized,distances_norm,depth):

    if depth == 2:
        allStateActions = np.full((4, 4), -1000,dtype=float)
        #Obtain allstateActions
        for i in range(len(allStateActions)):
            for j in range(len(allStateActions)):
                if adjacency_matrix[i,j]==1:
                    allStateActions[i,j]= -10* DZ_normalized[j] #-0.5*distances_norm[j]

        return allStateActions
    
    if depth == 3:
        allStateActions = np.full((8, 8), -1000,dtype=float)
        #Obtain allstateActions
        for i in range(len(allStateActions)):
            for j in range(len(allStateActions)):
                if adjacency_matrix[i,j]==1:
                    allStateActions[i,j]= - 0* DZ_normalized[j] - 1e10 *distances_norm[j]
        return allStateActions

    if depth == 4:
        allStateActions = np.full((16, 16), -1000,dtype=float)
        #Obtain allstateActions
        for i in range(len(allStateActions)):
            for j in range(len(allStateActions)):
                if adjacency_matrix[i,j]==1:
                    
                    allStateActions[i,j]= -0* DZ_normalized[j] - 1e5*distances_norm[j]
        return allStateActions