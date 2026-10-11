#ifndef __ELECTRONIC_LEVEL_H__
#define __ELECTRONIC_LEVEL_H__


/**
 * @brief disable gyro data updating
 */
void disable_electronic_level();
/**
 * @brief enable gyro data updating and display current levels
 */
void show_electronic_level();
extern int electronic_level_mode;
extern int electronic_level_thickness;
extern int electronic_level_type;
int electronic_level_is_number(void);
#ifdef CONFIG_M6II
void electronic_level_redraw_number(void);
#endif

#endif
