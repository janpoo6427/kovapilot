from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.tesla.interface import CarInterface as TeslaInterface
from opendbc.car.tesla.values import CAR as TESLA
from opendbc.car.toyota.interface import CarInterface as ToyotaInterface
from opendbc.car.toyota.values import CAR as TOYOTA


def car_params(brand, op_long=True):
  if brand == "tesla":
    CP = TeslaInterface.get_non_essential_params(getattr(TESLA, "TESLA_MODEL_Y_L", TESLA.TESLA_MODEL_Y))
  elif brand == "hyundai":
    CP = HyundaiInterface.get_non_essential_params(getattr(HYUNDAI, "HYUNDAI_IONIQ_9", HYUNDAI.HYUNDAI_IONIQ_5))
  else:
    CP = ToyotaInterface.get_non_essential_params(TOYOTA.TOYOTA_RAV4)
  CP.brand = brand
  CP.openpilotLongitudinalControl = op_long
  return CP
