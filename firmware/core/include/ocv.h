/**
 * @file ocv.h
 * @brief Open-circuit voltage vs state of charge for the reference NMC cell.
 */
#ifndef OCV_H
#define OCV_H

float ocv_from_soc(float soc);       /**< V at 25 degC, soc clamped to [0, 1]    */
float ocv_slope(float soc);          /**< dOCV/dSOC in V per unit SOC            */
float soc_from_ocv(float v);         /**< inverse lookup (monotonic table)      */

#endif /* OCV_H */
