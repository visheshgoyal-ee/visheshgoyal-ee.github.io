# Bungee Drop Calibration & Cord-Length Model (RStudio)
# Science Olympiad Bungee Drop: 5 m - 10 m target heights, 100 g - 500 g payloads.
# Two-stage cord: non-elastic paracord (coarse length) + balsa-aircraft flight rubber.

# 1. Empirical drop calibration dataset (replace with measured trial CSV if available)
trials <- data.frame(
  mass_g       = c(100, 150, 200, 250, 300, 350, 400, 450, 500),
  rubber_len_m = rep(1.00, 9),
  stretch_m    = c(0.86, 1.12, 1.35, 1.56, 1.75, 1.93, 2.10, 2.26, 2.41)
)

# 2. Fit smooth power-law / quadratic model for elastic stretch vs. payload mass
fit <- lm(stretch_m ~ poly(mass_g, 2, raw = TRUE), data = trials)
summary(fit)

# 3. Function to compute required upper paracord length (m) for any target drop & mass
#    target_m: desired drop distance (5.0 to 10.0 m)
#    mass_g:   payload mass (100 to 500 g)
#    rig_offset_m: attachment + payload clip height offset (m)
predict_paracord_m <- function(target_m, mass_g, rubber_len_m = 1.00, rig_offset_m = 0.08) {
  est_stretch <- as.numeric(predict(fit, newdata = data.frame(mass_g = mass_g)))
  round(target_m - rubber_len_m - est_stretch - rig_offset_m, 3)
}

# 4. Build competition lookup table (5 m to 10 m in 0.5 m steps, 100 g to 500 g)
lookup <- expand.grid(
  target_m = seq(5.0, 10.0, by = 0.5),
  mass_g   = seq(100, 500, by = 50)
)
lookup$paracord_m <- mapply(predict_paracord_m, lookup$target_m, lookup$mass_g)
write.csv(lookup, "bungee_lookup_table.csv", row.names = FALSE)

# 5. Plot calibration curve
plot(trials$mass_g, trials$stretch_m,
     pch = 19, col = "#1B365D",
     xlab = "Payload Mass (g)", ylab = "Elastic Stretch (m)",
     main = "Flight-Rubber Stretch Calibration Curve")
mass_seq <- seq(100, 500, by = 5)
lines(mass_seq, predict(fit, newdata = data.frame(mass_g = mass_seq)), col = "#2563EB", lwd = 2)
