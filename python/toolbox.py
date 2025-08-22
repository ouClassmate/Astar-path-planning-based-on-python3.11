import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import numpy as np


def matplotlib_color_to_binary(image_path:str, threshold:int=127)->tuple[np.ndarray, np.ndarray]:
    """
    使用matplotlib将彩色图片转换为二值矩阵
    """
    # 读取彩色图片
    color_image = mpimg.imread(image_path)

    # 转换为灰度图 (使用加权平均法)
    if color_image.ndim == 3:
        # RGB转灰度: 0.299*R + 0.587*G + 0.114*B
        gray_image = np.dot(color_image[..., :3], [0.299, 0.587, 0.114])
    else:
        gray_image = color_image

    # 应用阈值创建二值矩阵
    binary_matrix = 1-(gray_image > threshold).astype(np.uint8)

    return binary_matrix, gray_image

def draw_path(start, goal, binary_matrix, path, total_coordinate):
    plt.figure(figsize=(8, 8))
    plt.imshow(binary_matrix, cmap='gray')
    plt.title("Binary Image")
    plt.axis('off')

    # 创建RGB图像
    height, width = binary_matrix.shape
    rgb_image = np.zeros((height, width, 3), dtype=np.uint8)

    # 将二值矩阵复制到三个通道（创建灰度图像）
    rgb_image[..., 0] = binary_matrix * 255  # R
    rgb_image[..., 1] = binary_matrix * 255  # G
    rgb_image[..., 2] = binary_matrix * 255  # B


    for y, x in total_coordinate:
        if 0 <= y < height and 0 <= x < width:
            rgb_image[y, x] = [173, 216, 230]

    for y, x in path:
        if 0 <= y < height and 0 <= x < width:
            rgb_image[y, x] = [0, 0, 255]  # blue

    rgb_image[start[0], start[1]] = [255, 0, 0]  # red
    rgb_image[goal[0], goal[1]] = [0, 255, 0]   # green

    # 显示修改后的图像
    plt.imshow(rgb_image)
    plt.show()

# if __name__ == '__main__':
    # binary_matrix, gray_image = matplotlib_color_to_binary('./map/map.jpg', threshold=127)