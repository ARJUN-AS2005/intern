clc;
clear;
close all;

%% =========================================
% RNN (LSTM) FOR TEMPERATURE PREDICTION
% Using CSV Time-Series Dataset
%% =========================================

%% STEP 1: LOAD DATA

data = readtable('TEMP_ANNUAL_SEASONAL_MEAN.csv');

% Display column names (optional)
disp(data.Properties.VariableNames);

%% STEP 2: EXTRACT TEMPERATURE COLUMN
% 👉 Change column index if needed

temperature = data{:,2};      % <-- adjust column index if required
temperature = double(temperature);

%% STEP 3: REMOVE NaN VALUES (FIX 1)

temperature = rmmissing(temperature);

% Confirm no NaNs exist
disp(['NaN count: ', num2str(sum(isnan(temperature)))]);

%% STEP 4: NORMALIZE DATA

temperature = normalize(temperature);

%% STEP 5: CREATE INPUT SEQUENCES (FIX 2)
sequenceLength = 3;
X = {};
Y = [];

for i = 1:(length(temperature)-sequenceLength)
    X{i} = temperature(i:i+sequenceLength-1)';   % 1×3 (CORRECT)
    Y(i,1) = temperature(i+sequenceLength);
end



%% STEP 6: DEFINE LSTM NETWORK

layers = [
    sequenceInputLayer(1,"Name","input")
    lstmLayer(20,"OutputMode","last","Name","lstm")
    fullyConnectedLayer(1,"Name","fc")
    regressionLayer("Name","output")
];

%% STEP 7: TRAINING OPTIONS

options = trainingOptions('adam', ...
    'MaxEpochs',500, ...
    'InitialLearnRate',0.005, ...
    'Shuffle','every-epoch', ...
    'Verbose',0, ...
    'Plots','training-progress');

%% STEP 8: TRAIN THE NETWORK (ERROR-FREE)

net = trainNetwork(X, Y, layers, options);

%% STEP 9: TEST / PREDICT NEXT VALUE

testInput = {temperature(end-sequenceLength+1:end)};
testInput{1} = testInput{1}(:);   % ensure column format

predictedValue = predict(net, testInput);

%% STEP 10: DISPLAY RESULTS

disp('Last Known Temperature Values:');
disp(testInput{1}');

disp('Predicted Next Temperature Value (Normalized):');
disp(predictedValue);
