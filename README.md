# Multi-Agent Pickup and Delivery
This repo contains implementation of [Neural Adaptive Task Token Framework](https://arxiv.org/abs/2504.15130) (Neural ATTF) algorithm, used to solve the problem of Multi-Agent Pickup and Delivery (a generalization of Multi-Agent Path Finding) and a simulation envirionment used to test them.

To cite this work, 

```
@article{shah2025neural,
  title={Neural ATTF: A Scalable Solution to Lifelong Multi-Agent Path Planning},
  author={Shah, Kushal and Park, Jihyun and Choi, Seung-Kyum},
  journal={arXiv preprint arXiv:2504.15130},
  year={2025}
}
```


## Overview
<div align="justify">
Multi-Agent Pickup and Delivery (MAPD) is a fundamental problem in robotics, particularly in applications such as warehouse automation and logistics. Existing solutions often face challenges in scalability, adaptability, and efficiency, limiting their applicability in dynamic environments with real-time planning requirements. We present Neural ATTF (Adaptive Task Token Framework), a new algorithm that combines a Priority Guided Task Matching (PGTM) Module with Neural STA* (Space-Time A*), a data-driven path planning method. Neural STA* enhances path planning by enabling rapid exploration of the search space through guided learned heuristics and ensures collision avoidance under dynamic constraints. PGTM prioritizes delayed agents and dynamically assigns tasks by prioritizing agents nearest to these tasks, optimizing both continuity and system throughput. Experimental evaluations against state-of-the-art MAPD algorithms, including TPTS, CENTRAL, RMCA, LNS-PBS, and LNS-wPBS, demonstrate the superior scalability, solution quality, and computational efficiency of Neural ATTF. These results highlight the framework's potential for addressing the critical demands of complex, real-world multi-agent systems operating in high-demand, unpredictable settings.

## Requirements
The code has been tested with Python version 3.6.9.
All the packages needed to run the code can be found in the file `requirements.txt`. To install all the requirements, run the following command:

```
pip install -r requirements.txt
```

## How to Use 

1. To replicate the Scalability Analysis of Neural STA*, set the *input_path* and *input_name* to the desired map and run the following command:

```
python experiment_NeuralSTA.py
```

2. To replicate the Efficiency Analysis and Scalability Analysis of Neural ATTF, run the following line of code:

```
python experiment_NeuralATTF.py
```

3. To run the algorithm on an arbitrary map, follow these instructions:
    i. Go to the `config.json` file.

    ii. If you have the YAML file for the map, leave the *map_path* field blank empty and fill in the *input_path* and *input_name* fields for the location and name of the YAML file.

    iii. If you have a map file (`xyz.map`), set its complete path in the *map_path* field: `map_path: "/path/to/mapfile/xyz.map"`, along with *input_path* and *input_name* fields for the location and name of the YAML file to be generated.

    iv. Set the desired parameters:
    - *n_goals*: number of goals
    - *task_freq*: Frequency of task arrival
    - *max_iter*: Maximum number of iterations in a single A* search
    - *delay_probability*: Probability of delay for an agent at each timestep.

    v. Finally if you have an encoder trained, run the following line of code:
    ```
    python test.py -model_path /path/to/encoder/model.ckpt
    ```
    
    vi. If you do not have an encoder model, and would like to run the algorithm without an encoder, run:
    ```
    python test.py
    ```

Some maps and their YAML files are provided in the `examples` and `Environments` folder respectively. Codes to generate a .map file from .yaml file and vice versa are also provided in `examples` folder.
