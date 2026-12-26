"""Point admission from the bounded Rolling controller contract."""


def point_capacity(parameters):
    capacity = parameters['buffer_capacity']
    if type(capacity) is not int or not 2 <= capacity <= 256:
        raise ValueError('invalid Rolling buffer_capacity')
    return capacity
