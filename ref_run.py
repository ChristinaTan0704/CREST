import csv
import os
import shutil
import numpy as np

csvName = "run_all.csv"
if not os.path.exists(csvName):
    headers = ["optType", "mapSize", "agentNum", "makeSpan", "stepPerTask", "wholeTime", "firstCBSTime", "otherTime",
               "succ", "error1(timeout)", "error2(others)",
               "subopt", "lenPath", "sumPath", "timeReplan", "timeRes", "sumRes", "sumIdle"]
    with open(csvName, "a+") as f:
        f_csv = csv.writer(f)
        f_csv.writerow(headers)


def readData(fileName, col, omitEmpty=False):
    '''
    col
    0: init time(EECBS)
    1: other time(EECBS)
    2: other time(match)
    3: whole time
    4: makespan
    5: w/RoundBasedMatch
    6: w/SkipConflict
    7: sum of cost
    8: sum of EECBS original plan
    11:sum of idle plan
    13:minimum number of agent required
    '''
    if (col == 2):
        data = readData(fileName, 3, omitEmpty) - readData(fileName, 0, omitEmpty) - readData(fileName, 1, omitEmpty)
        if omitEmpty:
            return data
        for i in range(0, 50):
            if data[i] == 0:
                data[i] = -1
        return data
    tx = []
    with open(fileName, 'r') as f:
        lines = f.readlines()
        for line in lines:
            item = line.split()
            tx.append(float(item[col]))
    if omitEmpty == True:
        return np.array(tx)
    valid = {}
    id = 0
    with open(fileName, 'r') as f:
        lines = f.readlines()
        for line in lines:
            item = line.split()
            if (int(item[0]) == 0):
                valid[id] = True
            id += 1
    assert (len(valid) == len(tx))
    now = 0
    x = []
    for i in range(0, 50):
        if i in valid:
            x.append(tx[now])
            now += 1
        else:
            x.append(-1)
    return np.array(x)


def run_test(ass, mapSizes, optTypes):
    for sz in mapSizes:
        optI = 0
        # ass = [i for i in range(2,60)]
        for a in ass:
            for opt in optTypes:
                optI += 1
                if os.path.exists("data.txt"):
                    os.remove("data.txt")
                if os.path.exists("error.txt"):
                    os.remove("error.txt")
                for i in range(1, 51):
                    for seed in range(1000, 1001):
                        print("=====" + str(i))
                        print("x64\Release\EECBS.exe -m ../data_generator/" + str(sz) + "/" + str(
                            i) + ".map -a ../data_generator/" + str(sz) + "/" + str(
                            i) + ".scen -o test.csv --outputPaths=paths.txt -k " + str(a) + " -t 600 --seed=" + str(
                            seed) + " " + opt)
                        os.system("x64\Release\EECBS.exe -m ../data_generator/" + str(sz) + "/" + str(
                            i) + ".map -a ../data_generator/" + str(sz) + "/" + str(
                            i) + ".scen -o test.csv --outputPaths=paths.txt -k " + str(a) + " -t 600 --seed=" + str(
                            seed) + " " + opt)
                suffix = sz + "_" + opt + "022600_" + str(a) + "_c5" + str(optI)
                shutil.copyfile("error.txt", "data/error_" + suffix + ".txt")
                shutil.copyfile("data.txt", "data/data_" + suffix + ".txt")
                file = "data.txt"
                with open("exp.txt", "a+") as f:
                    f.write(suffix+" "+
                            str(np.average(readData(file, 4, True)))+" "+
                            str(np.average(readData(file, 7, True)))+" "+
                            str(np.average(readData(file, 3, True)))+" "+
                            str(np.average(readData(file, 3, True)) - np.average(readData(file, 0, True)))+"\n")
                fT = []
                mS = []
                fO = []
                fI = []
                e1 = 0
                e2 = 0
                g1 = []
                g2 = []
                g3 = []
                g4 = []
                g5 = []
                g6 = []
                g7 = []
                subopt = 1.0
                with open("error.txt", "r") as f:
                    for line in f:
                        data = line.split()
                        if (int(data[0]) == 1):
                            e1 += 1
                        if (int(data[0]) == 2):
                            e2 += 1
                        subopt = max(subopt, float(data[1]))
                with open("data.txt", "r") as f:
                    for line in f:
                        data = line.split()
                        if (len(data) >= 7):
                            fT.append(float(data[3]))
                            mS.append(float(data[4]))
                            fO.append(float(data[2]))
                            fI.append(float(data[0]))
                            g1.append(float(data[7]))
                            g2.append(float(data[8]))
                            g3.append(float(data[9]))
                            g4.append(float(data[10]))
                            g5.append(float(data[11]))
                            g6.append(float(data[12]))
                            g7.append(float(data[1]))
                succ = len(fT) / 50
                fT = sum(fT) / len(fT)
                mS = sum(mS) / len(mS)
                fO = sum(fO) / len(fO)
                fI = sum(fI) / len(fI)
                g1 = sum(g1) / len(g1)
                g2 = sum(g2) / len(g2)
                g3 = sum(g3) / len(g3)
                g4 = sum(g4) / len(g4)
                g5 = sum(g5) / len(g5)
                g6 = sum(g6) / len(g6)
                g7 = sum(g7) / len(g7)
                datas = [opt, sz, str(a), mS, "notuseful", fT, fI, fO, succ, e1, e2, subopt, g1, g2, g3, g4, g5, g6, g7]
                print(datas)
                with open(csvName, "a+") as f:
                    f_csv = csv.writer(f)
                    f_csv.writerow(datas)


# mapSizes=["52-w4"]
# mapSizes=["12-2","14-2","16-2","18-2","20-2","22-2","24-2"]
# mapSizes = ["8","10"]
# optTypes = []
# optTypes.append(" --fut=0 --skp=0 --bal=1")
# optTypes.append(" --fut=4 --skp=0 --bal=1")
# optTypes.append(" --fut=4 --skp=1 --bal=0")
# optTypes.append(" --fut=4 --skp=1 --bal=1")
# optTypes.append(" --fut=4 --skp=0 --bal=1 --suboptimality=1.3")
# optTypes.append(" --fut=4 --skp=0 --bal=1 --suboptimality=1.2")
# optTypes.append(" --fut=4 --skp=0 --bal=1 --suboptimality=1.1")
# optTypes.append(" --fut=4 --skp=0 --bal=1 --suboptimality=1.0")
# optTypes.append(" --fut=4 --skp=0 --bal=1 --suboptimality=1.2 --usepp=1 --priorpp=1")
# optTypes.append(" --fut=0 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=0 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=2 --skp=0 --bal=0 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=0 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
# optTypes.append(" --fut=4 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
# optTypes.append(" --fut=6 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=8 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
# optTypes.append(" --fut=10 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
# optTypes.append(" --fut=999 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --disjointSplitting=1")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --rectangleReasoning=0")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --corridorReasoning=0")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --inadmissibleH=Global")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --inadmissibleH=Path")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --inadmissibleH=Local")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=2 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=3 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=4 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=5 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=6 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=8 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1")
# optTypes.append(" --fut=999 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0")
def quick_verify():
    m = ["20-2"]
    o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0"]
    a = [1]
    run_test(a, m, o)
    '''
    m = ["10", "24-3", "32-2"]
    o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.4 --usepp=0 --priorpp=0"]
    a = [1]
    run_test(a, m, o)

    m = ["12", "40-2", "48-2"]
    o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --priorpp=0"]
    a = [1]
    
    run_test(a, m, o)
    '''


# quick_verify()
'''
m=["12-2","14-2","16-2","18-2","20-2","22-2","24-2","8"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 --nocycle=1"]
a=[4,8]
run_test(a,m,o)

m=["10","24-3","32-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.4 --usepp=0 --priorpp=0 --nocycle=1"]
a=[4,8]
run_test(a,m,o)

m=["12","40-2","48-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --priorpp=0 --nocycle=1"]
a=[4,8]

run_test(a,m,o)
'''
'''
m=["24","64-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=1"]
a=[8,16]
run_test(a,m,o)

m=["96-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=2.0 --usepp=0 --priorpp=0 --nocycle=1"]
a=[8]

run_test(a,m,o)

m=["32-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.4 --usepp=0 --priorpp=0 --nocycle=1"]
a=[32]

run_test(a,m,o)

m=["40-2","48-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --priorpp=0 --nocycle=1"]
a=[32]

run_test(a,m,o)

m=["27-w4"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=0"]
a=[32]
run_test(a,m,o)


m=["24"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=1"]
a=[8]
run_test(a,m,o)

m=["64-2-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=0"]
a=[100,400]

run_test(a,m,o)

m=["96-2-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=0"]
a=[32, 100]

run_test(a,m,o)

m=["64-2-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --priorpp=0 --nocycle=0"]
a=[8,32]

run_test(a,m,o)

m=["48-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --priorpp=0 --nocycle=0"]
a=[8,32]

run_test(a,m,o)



m = ["S24-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0"]
a = [1]

run_test(a, m, o)

m = ["S32-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.4 --usepp=0"]
a = [1]
run_test(a, m, o)

m = ["S40-2", "S48-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0"]
a = [1]

run_test(a, m, o)

m = ["S24-4", "S64-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a = [1]
run_test(a, m, o)

m = ["S96-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=2.0 --usepp=0"]
a = [1]

m = ["S27-w"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a = [1]

run_test(a,m,o)

m=["S64-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a=[32,100]

run_test(a,m,o)

m=["S96-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a=[32, 100]

run_test(a,m,o)

m=["S39-w"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[8,32]

run_test(a,m,o)

m=["S51-w"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[8,32]

run_test(a,m,o)

m=["S48-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1"]
a=[32]

run_test(a,m,o)

m=["S64-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[32, 100]

run_test(a,m,o)

m=["S96-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[32, 100]

run_test(a,m,o)


m = ["S32-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.4 --usepp=0"]
a = [8]
run_test(a, m, o)

m = ["S48-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0"]
a = [8, 32]

run_test(a, m, o)

m = ["S64-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a = [1, 100]
run_test(a, m, o)

m = ["S27-w"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a = [1, 8, 32]
run_test(a, m, o)

m = ["S96-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a = [1, 32, 100]

run_test(a, m, o)



m=["S39-w"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[8,32]

run_test(a,m,o)

m=["S39-w"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a=[8,32]

run_test(a,m,o)

m=["S51-w"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[8,32]

run_test(a,m,o)


m=["S48-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1"]
a=[32]

run_test(a,m,o)

m=["S48-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0"]
a=[32]

run_test(a,m,o)

m=["S64-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[32, 100]

run_test(a,m,o)

m=["S64-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a=[32, 100]

run_test(a,m,o)

m=["S96-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[32, 100]

run_test(a,m,o)

m=["S96-2"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a=[32, 100]

run_test(a,m,o)

m=["S27-w"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[8,32]

run_test(a,m,o)

m=["S27-w"]
o=[" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a=[8,32]

m = ["S32-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.4 --usepp=0 --mlapp=1"]
a = [1]
run_test(a, m, o)

m = ["S48-2"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1"]
a = [1]

run_test(a, m, o)
'''
m = ["S64-400"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0"]
a = [400]
run_test(a, m, o)
'''
m = ["S64-400"]
o = [" --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1"]
a = [400]
run_test(a, m, o)
'''

