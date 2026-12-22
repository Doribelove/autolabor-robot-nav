"""Encode independent views concurrently without changing quality or order."""
import cv2


def encode_images(images, quality, executor=None):
    def encode(item):
        name, image = item
        ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise ValueError('Cannot encode camera '+name)
        return name, jpeg.tobytes()

    items = list(images.items())
    return dict(map(encode, items) if executor is None else executor.map(encode, items))
