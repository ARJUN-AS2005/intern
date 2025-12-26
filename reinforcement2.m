%% Advanced Motor Control RL: Position + Velocity
clc; clear;

%% Motor Setup
positions = 1:10;             % discrete positions
velocities = -1:1;            % velocity: -1, 0, +1
goalPos = 10;                  % target position

numStates = length(positions) * length(velocities);  % total states
numActions = 3;                % 1=decelerate, 2=maintain, 3=accelerate

%% Q-table Initialization
Q = zeros(numStates, numActions);

%% RL Parameters
alpha = 0.1;
gamma = 0.9;
epsilon = 0.2;
numEpisodes = 500;

%% Map (position, velocity) to single state index
stateToIndex = @(pos, vel) (pos-1)*length(velocities) + find(velocities==vel);

%% Q-Learning Loop
for episode = 1:numEpisodes
    pos = 1; vel = 0;  % start at position 1 with zero velocity
    state = stateToIndex(pos, vel);
    
    while pos ~= goalPos
        % Choose action (epsilon-greedy)
        if rand < epsilon
            action = randi(numActions);
        else
            [~, action] = max(Q(state,:));
        end
        
        % Take action
        [posNext, velNext, reward] = motorNextStateReward(pos, vel, action, positions, velocities, goalPos);
        nextState = stateToIndex(posNext, velNext);
        
        % Update Q-value
        Q(state, action) = Q(state, action) + alpha * (reward + gamma * max(Q(nextState,:)) - Q(state, action));
        
        % Move to next state
        pos = posNext; vel = velNext; state = nextState;
    end
end

%% Display Trained Q-Table
disp('Trained Q-Table (Advanced Motor Control):');
disp(Q);

%% Test: Run motor from start to goal
pos = 1; vel = 0; path = pos;
state = stateToIndex(pos, vel);
while pos ~= goalPos
    [~, action] = max(Q(state,:));
    [posNext, velNext, ~] = motorNextStateReward(pos, vel, action, positions, velocities, goalPos);
    path = [path posNext];
    pos = posNext; vel = velNext;
    state = stateToIndex(pos, vel);
end
disp('Optimal motor path:');
disp(path);

%% --- Function to compute next state and reward ---
function [posNext, velNext, reward] = motorNextStateReward(pos, vel, action, positions, velocities, goalPos)
    % Actions: 1=decelerate, 2=maintain, 3=accelerate
    acc = [-1 0 1];
    velNext = vel + acc(action);
    
    % Clamp velocity to allowed range
    velNext = max(min(velNext, max(velocities)), min(velocities));
    
    % Update position
    posNext = pos + velNext;
    
    % Keep within bounds
    posNext = max(min(posNext, max(positions)), min(positions));
    
    % Reward: +10 if goal reached, -1 for each step, -0.5 for zero velocity
    if posNext == goalPos
        reward = 10;
    else
        reward = -1;
        if velNext == 0
            reward = reward - 0.5;  % discourage stopping
        end
    end
end
