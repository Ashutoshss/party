import math

def degree_to_radian(degree):
    return degree * (math.pi / 180)

def radian_to_degree(radian):
    return radian * (180 / math.pi)  

if __name__ == '__main__':
    # z = 0.97 - 0.859197
    z = 3.14 - 1
    # print(degree_to_radian(z))
    print(radian_to_degree(z))
