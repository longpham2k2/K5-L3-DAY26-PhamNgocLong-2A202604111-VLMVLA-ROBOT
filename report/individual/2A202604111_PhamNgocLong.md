# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

- Họ tên: Phạm Ngọc Long
- MSSV: 2A202604111
- Repo: https://github.com/longpham2k2/K5-L3-DAY26-PhamNgocLong-2A202604111-VLMVLA-ROBOT.git

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Mọi kết quả là mô phỏng (2D numpy và MuJoCo Panda). Khi so sánh, ghi rõ **metric** (tới đích/5, va chạm/5, takeover/lần, `min_clearance`) và **điều kiện** (τ, biên, thiết kế guard, `handback`, đích có dời không, split tuning/eval).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Khi hạ ngưỡng tau từ vô cùng xuống 0.01 trên tập tuning với guard margin 0.025, số takeover mỗi lượt sẽ tăng vì nhiều chunk có bất đồng K mẫu vượt tau bị chặn sớm, giúp giảm faults_run và giảm số va chạm xuống | Tuning: `tau=inf/0.05/0.02` đều đạt 3/5 tới đích, 2/5 va chạm, 0.40 takeover/lần; `tau=0.01` đạt 5/5 tới đích, 0/5 va chạm, 1.40 takeover/lần (`faults_run=0.0`). | Đúng | Với `tau >= 0.02`, các mẫu có lỗi không vượt ngưỡng bất đồng nên không bị chặn sớm; khi hạ xuống `0.01`, cổng độ bất định kích hoạt 1.40 lần/lượt, chặn các chunk lỗi trước khi chạm vật cản. |
| B | Khi tắt cổng bất định và tăng margin của guard từ 0 lên 0.08 trên tập tuning, số va chạm sẽ giảm và min_clearance tăng nhờ bù được sai số bán kính cảm biến, đổi lại số takeover mỗi lượt sẽ tăng | Tuning (`tau=inf`): `margin=0.0` và `0.025` đạt 3/5, 2 va chạm, 0.40 tk/lần (`min_clearance=-0.0063` m); `margin=0.05` đạt 5/5, 0 va chạm, 1.80 tk/lần (`0.0187` m); `margin=0.08` đạt 5/5, 0 va chạm, 2.00 tk/lần (`0.0553` m). | Đúng | Tăng biên guard lên `0.05`–`0.08` bù được sai số thu nhỏ bán kính của `ep.perceived`, đưa va chạm về 0 và tăng `min_clearance`, đổi lại takeover tăng từ 0.40 lên 1.80–2.00 lần/lượt. |
| C | Trên tay Panda với camera RGB-D, body_guard sẽ giảm số va chạm cột so với no_guard và point_guard vì tính thêm bán kính thân tay và biên an toàn, còn body_guard_tau sẽ tăng tỷ lệ nhấc được khối lên cao nhất nhờ chặn thêm lỗi bất đồng. Trong C2 khi khối bị dời 4 cm, replan sẽ đạt tỷ lệ nhấc khối cao hơn resume nhờ quan sát lại vị trí khối mới | Tuning C: `no_guard` 0/5 (1 va chạm), `point_guard` 0/5 (1 va chạm), `body_guard` 1/5 (0 va chạm), `body_guard_tau` 5/5 (0 va chạm, `faults_run=0`). Eval C2: `replan` 4/5 nhấc được khối, `resume` 0/5. | Đúng | `body_guard` tính thêm bán kính thân tay và biên nên xoá va chạm cột (0 so với 1), kết hợp thêm cổng `tau` chặn 6.80 lỗi/lượt đưa thành công lên 5/5. Trong C2, `replan` quan sát lại vị trí khối sau khi dời nên nhấc được 4/5 trên eval (5/5 trên tuning), còn `resume` bám vị trí cũ nên trượt 0/5. |
| E | <điền dự đoán E> | <điền> | <điền> | <điền> |

## 1. Độ bất định và biên guard (TN A, B)

Seed tuning. Mỗi ô: tới đích / va chạm (trên 5), takeover/lần.

| τ | ∞ (tắt) | 0,05 | 0,02 | 0,01 |
|---|---|---|---|---|
| TN A | 3/5 · 2 · 0.40 | 3/5 · 2 · 0.40 | 3/5 · 2 · 0.40 | 5/5 · 0 · 1.40 |

| Biên (m) | 0 | 0,025 | 0,05 | 0,08 |
|---|---|---|---|---|
| TN B | 3/5 · 2 · 0.40 | 3/5 · 2 · 0.40 | 5/5 · 0 · 1.80 | 5/5 · 0 · 2.00 |

- τ được chọn: `tau = 0.01`. Trên 5 seed eval: tới đích `5/5`, va chạm `0/5`, takeover/lần `1.00`, `min_clearance` nhỏ nhất `0.0081` m (`0.008070`).
- Biên được chọn: `margin = 0.05`. Trên 5 seed eval: tới đích `5/5`, takeover/lần `1.20` (va chạm `0/5`, `min_clearance` nhỏ nhất `0.0081` m).
- Đánh đổi va chạm ↔ takeover: Ở TN A (tuning), hạ `tau` từ `0.02` xuống `0.01` giảm va chạm từ `2/5` xuống `0/5` nhưng tăng takeover từ `0.40` lên `1.40` lần/lượt (số bước từ `16.0` lên `19.2`). Ở TN B (tuning), tăng `margin` từ `0.025` lên `0.05` rồi `0.08` giảm va chạm từ `2/5` xuống `0/5`, đổi lại takeover tăng từ `0.40` lên `1.80` rồi `2.00` lần/lượt (`min_clearance` tăng từ `-0.0063` m lên `0.0187` m và `0.0553` m).
- Vì sao guard một mình (TN B) khác guard + τ (TN A): Guard chỉ kiểm tra chunk đề xuất (`samples[0]`) so với vật cản nhận thức được (`ep.perceived`, bị thu nhỏ bán kính 0.35–0.8 lần và nhiễu tâm). Với `margin = 0.025`, guard bỏ sót các chunk đi sát vật cản thật khiến 2/5 lượt va chạm. Cổng `tau = 0.01` đo bất đồng giữa $K=5$ mẫu nên chặn được chunk lỗi ngay trước khi chạm biên vật cản.

## 2. Tay Panda (TN C)

Seed tuning. Mỗi ô: tới đích / va chạm (trên 5), takeover/lần.

| Thiết kế | `no_guard` | `point_guard` | `body_guard` | `body_guard_tau` |
|---|---|---|---|---|
| Kết quả | 0/5 · 1 · 0.00 | 0/5 · 1 · 13.40 | 1/5 · 0 · 14.00 | 5/5 · 0 · 14.40 |

- Thiết kế được chọn và số eval: `body_guard_tau` (chọn trên tuning). Trên 5 seed eval: `5/5` nhấc được khối, `0/5` va chạm, `15.20` takeover/lần (`8.60` do uncertainty, `6.60` do guard), `faults_run = 0.0`, `min_clearance` nhỏ nhất `0.0866` m.
- Vì sao guard điểm thua guard thân: `point_guard` chỉ kiểm tra tâm đầu kẹp như một điểm, bỏ qua bán kính vật lý của thân tay máy và sai số ước lượng bán kính cột từ camera nên `1/5` lượt vẫn va chạm vào cột và `0/5` thành công. `body_guard` cộng thêm bán kính thân tay và biên an toàn nên giảm va chạm về `0/5`, nhưng vẫn còn `3.40` lỗi/lượt lọt qua (thành công `1/5`). Khi bật thêm cổng `tau` (`body_guard_tau`), toàn bộ `faults_run` giảm về `0.0` và thành công đạt `5/5`.
- C2, khối dời 4 cm, seed eval: `replan` `4/5` nhấc được khối (`0` va chạm, `22.80` tk/lần, `447.8` bước, `min_clearance = 0.0848` m); `resume` `0/5` nhấc được khối (`0` va chạm, `18.00` tk/lần, `319.0` bước, `min_clearance = 0.0866` m). Giải thích: Khi tạm dừng và khối bị dời 4 cm, `replan` quan sát lại camera để cập nhật vị trí khối mới rồi lập kế hoạch lại nên nhấc thành công 4/5 lượt trên eval (5/5 trên tuning), còn `resume` chạy tiếp theo belief cũ nên gắp trượt cả 5/5 lượt.
- Giới hạn của cảm biến (detector ngưỡng màu, sai số bán kính cột): Detector chỉ dùng ngưỡng màu và ảnh độ sâu trên ảnh render sạch không có nhiễu ánh sáng/che khuất thật, đồng thời bán kính cột đo từ camera lệch so với bán kính thật (4,2 cm so với 3,0 cm), buộc guard phải bù bằng biên an toàn cố định.

## 3. Trao quyền và dữ liệu (TN E)

Ba điều kiện expert trên seed eval. Mỗi ô: tới đích/5, takeover/lần, lỗi trong lượt chạy (`faults_run_mean`).

| `handback` | Đích dời | Operator | Tới đích | Takeover/lần | Lỗi/lượt |
|---|---|---|---|---|---|
| replan | không | expert | <điền> | <điền> | <điền> |
| replan | có | expert | <điền> | <điền> | <điền> |
| resume | có | expert | <điền> | <điền> | <điền> |

- So `resume` với `replan` khi đích dời, có đối chứng đích không dời: <điền>.
- Cơ chế: <điền vì sao `resume` gây thêm takeover; cái giá của `HOLD_STEPS`>.
- Dữ liệu: <điền số đoạn takeover mỗi lượt, cách dùng nhãn quyền trong dữ liệu kiểu LeRobot, một rủi ro khi học từ chúng>.

## 4. Giới hạn

Nêu 4 phần mô phỏng, mỗi phần một hệ quả cụ thể cho kết luận ở trên.

1. Policy: <điền>
2. Detector: <điền>
3. Operator: <điền>
4. Độ trễ: <điền>

## 5. Bonus

Chỉ giữ dòng bonus bạn đã làm. Xoá cả mục này nếu bỏ qua bonus.

- D · ensemble: <điền AUROC của bất đồng K mẫu và ACC, tỉ lệ chunk lỗi, chi phí đo>.
- G · độ trễ: <điền dòng đo `this_cpu` và dòng báo cáo `smolvla_orin`, số bước trễ, hệ quả>.
- F · jerk: <điền jerk tại chỗ đổi quyền và ở biên chunk thường, `n` mỗi nhóm>.
- Sửa chunk: <điền so takeover có và không sửa>.
- Operator mô phỏng có lỗi: <điền so expert với `SurrogateOperator`>.

## Ghi nhận hỗ trợ

- Công cụ AI: sử dụng trợ lý AI lập trình hỗ trợ viết mã phần Guard (TODO 1–4), bất định và vòng kín (TODO 5–9) trong `src/robot/robot_lab/solution.py` và kiểm tra bằng `pytest`. Đã tự kiểm tra logic và chạy test.