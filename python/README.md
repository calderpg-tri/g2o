# g2opy - Python Bindings for g2o

This is a Python binding of [g2o](https://github.com/RainerKuemmerle/g2o), a C++ library for graph-based optimization.

The binding code is based on [g2opy](https://github.com/uoip/g2opy.git) by qihang@outlook.com.

## Features

g2opy provides high-level Python bindings for most common g2o use cases:

- **Optimization Algorithms**: Gauss-Newton, Levenberg-Marquardt, Dogleg
- **Linear Solvers**: Dense, Eigen, PCG, CSparse, CHOLMOD
- **SLAM Types**:
  - **2D SLAM**: SE2 poses, XY points, pose-to-pose/point constraints
  - **3D SLAM**: SE3 poses, XYZ points, pose-to-pose/point constraints
  - **SLAM Priors**: Pose priors, point priors, offset constraints
- **Bundle Adjustment (SBA)**: Multiple camera models and projection edges
- **SIM3 Optimization**: Similarity transforms with scale
- **ICP**: Generalized Iterative Closest Point (GiCP)
- **Sensor Calibration**: SCLAM2D and multi-sensor calibration

## Usage

### Basic Optimization Example

```python
import g2opy

# Create optimizer
optimizer = g2opy.SparseOptimizer()
solver = g2opy.BlockSolverSE2(g2opy.LinearSolverCholmodSE2())
solver.setAlgorithm(g2opy.OptimizationAlgorithmLevenberg())
optimizer.setSolver(solver)

# Add vertices and edges
v1 = g2opy.VertexSE2()
v1.setId(0)
v1.setEstimate(g2opy.SE2(0, 0, 0))
optimizer.addVertex(v1)

# ... add more vertices and edges ...

# Optimize
optimizer.initializeOptimization()
optimizer.optimize(50)
```

### Creating Types by Factory

You can dynamically create vertices and edges using the Factory pattern:

```python
factory = g2opy.Factory()

# List all available types
all_types = factory.known_types()
print("Available types:", all_types)

# Create edge by type name
edge = factory.construct("EDGE_SE2")  # Creates EdgeSE2
```

### User-Defined Types

For dynamic optimization variables, you can use `VectorXVertex` and `VariableVectorXEdge`:

```python
import g2opy
import numpy as np

# Create a dynamic vertex
vertex = g2opy.VectorXVertex()
vertex.setId(0)
vertex.setDimension(3)  # 3-dimensional
vertex.setEstimate(np.array([1.0, 2.0, 3.0]))

# Create a dynamic edge
edge = g2opy.VariableVectorXEdge()
edge.setVertex(0, vertex)
edge.setMeasurement(np.array([1.5, 2.5, 3.5]))
edge.setInformation(np.eye(3))

# Subclass for custom behavior
class CustomEdge(g2opy.VariableVectorXEdge):
    def compute_error(self):
        # Custom error computation
        v = self.vertex(0).estimate()
        measurement = self.measurement()
        self.error = v - measurement

    def linearize_oplus(self):
        # Custom linearization
        self.jacobianOplusXi = -np.eye(len(self.vertex(0).estimate()))
```

## Core Classes

### Optimizer

- `SparseOptimizer`: Main optimization framework
- `OptimizationAlgorithm`: Base class for optimization algorithms
  - `OptimizationAlgorithmGaussNewton`
  - `OptimizationAlgorithmLevenberg`
  - `OptimizationAlgorithmDogleg`

### Solvers

- `BlockSolver`: Base template for block solvers
  - `BlockSolverSE2`, `BlockSolverSE3`, `BlockSolverSim3`
- `LinearSolver`: Base class for linear solvers
  - `LinearSolverDense`, `LinearSolverEigen`
  - `LinearSolverPCG`, `LinearSolverCSparse`, `LinearSolverCholmod`

### Graph Elements

- `HyperGraph`: Graph structure
- `OptimizableGraph`: Base graph with vertices and edges
- `VertexContainer`: Base vertex class
- `EdgeContainer`: Base edge class

### Eigen Types

- `Quaternion`: Double-precision quaternion
- `Isometry2d`, `Isometry3d`: Rigid transformations
- `Rotation2d`: 2D rotation
- `AngleAxis`: Angle-axis representation
- `SE2`, `SE3Quat`: Special Euclidean groups

### Factory

- `Factory`: Dynamic type creation and registration
  - `construct(tag)`: Create vertex/edge by registered name
  - `known_types()`: List all registered types
  - `type_info(tag)`: Get dimension and structure information

### Parameters

- `Parameter`: Global optimization parameters
- `ParameterContainer`: Parameter storage
- Support for calibration parameters (camera intrinsics, SE2/SE3 offsets)

## Sparse Block Matrix

Work with sparse block-structured matrices:

```python
sbm = g2opy.SparseBlockMatrixX()
sbm.resize(rows, cols)

# Check and access blocks
if sbm.has_block(r, c):
    block = sbm.block(r, c)

# Write to Octave format
sbm.write_octave("matrix.mat")
```

## Type Groups

Types are organized by category:

- **SLAM 2D**: `VertexSE2`, `VertexPointXY`, `EdgeSE2`, `EdgeSE2PointXY`, etc.
- **SLAM 3D**: `VertexSE3`, `VertexPointXYZ`, `EdgeSE3`, `EdgeSE3PointXYZ`, etc.
- **Bundle Adjustment**: `EdgeProjectXYZ2UV`, `EdgeStereoSE3ProjectXYZ`, etc.
- **SIM3**: `VertexSim3Expmap`, `EdgeSim3`, `EdgeSim3ProjectXYZ`
- **ICP**: `VertexStereoCamera`, `EdgeGiCP`, `EdgeStereoCamera`
- **SCLAM2D**: `VertexOdomDifferentialParams`, `EdgeSE2SensorCalib`

## Requirements

- Python 3.7+
- Eigen3
- pybind11 (included via CMake FetchContent)
- g2o (from this repository)

## Building

The Python bindings are built as part of the main g2o CMake build:

```bash
cd g2o/build
cmake .. -DBUILD_PYTHON_BINDINGS=ON
make -j4
```

The compiled module will be in `build/lib/g2opy.*.so`.

## Tips & Tricks

### Accessing Jacobian Information

```python
edge = g2opy.EdgeSE2()
# ... set vertices and measurement ...
edge.computeError()
edge.linearizeOplus()

# Access Jacobian
J = edge.jacobianOplusXi  # w.r.t. first vertex
```

### Robust Kernels

```python
# Create edge with robust kernel
edge = g2opy.EdgeSE2()
edge.setRobustKernel(g2opy.RobustKernelHuber())

# Configure kernel
kernel = edge.robustKernel()
kernel.setDelta(1.0)
```

### Initial Estimate Propagation

Propagate initial estimates through the graph:

```python
estimator = g2opy.EstimatePropagator(optimizer.graph())
estimator.propagate()
```

### Marginal Covariance

Compute marginal covariance for selected vertices:

```python
optimizer.initializeOptimization()
optimizer.optimize(50)
optimizer.computeMarginals()

# Get covariance for vertex 0
marginal = optimizer.marginalCovarianceBlock(0, 0)
```

## What's New in This Version

### Version Improvements (2025)

**Improved Type Coverage:**
- Added 4 missing SLAM 2D edge types (prior, XY prior, point prior)
- Added 5 missing SLAM 3D edge types (prior, XYZ prior, point prior, depth, disparity)
- Now 29-33% more SLAM types available for common operations

**Better Developer Experience:**
- **Type Stub File**: Full IDE autocomplete support with `g2opy.pyi`
- **Factory API**: Create vertices/edges dynamically by type name using `Factory.construct()`
- **Type Information**: Query dimension and structure via `Factory.type_info()`
- **Improved GIL Management**: Long operations release Python GIL for better threading

**Enhanced Documentation:**
- Expanded README with comprehensive API reference
- Advanced examples demonstrating custom edges and bundle adjustment
- Better docstrings for core classes

**Code Quality:**
- Fixed 8 TODOs in Python binding code
- Improved memory management in factory and solvers
- Documented design decisions (e.g., why base classes aren't exposed)

### Migration Guide

If you're upgrading from an older g2opy version:

**1. Factory Pattern (NEW)**
```python
# Old: Direct instantiation
edge = g2opy.EdgeSE2()

# New: Also supports factory creation
factory = g2opy.Factory()
edge = factory.construct("EDGE_SE2")  # Same result, more flexible
```

**2. Type Information (NEW)**
```python
factory = g2opy.Factory()
info = factory.type_info("EDGE_SE2")
print(f"Dimension: {info.dimension}")
print(f"Error dimension: {info.error_dimension}")
```

**3. New SLAM Types Available**
```python
# Previously unavailable, now working:
edge_prior = g2opy.EdgeSE2Prior()      # 2D pose prior
edge_xyz_prior = g2opy.EdgeXYZPrior()  # 3D point prior
edge_depth = g2opy.EdgeSE3PointXYZDepth()  # 3D depth measurement
```

**4. IDE Support (NEW)**
Install the type stubs (`g2opy.pyi`) alongside the compiled module:
```bash
# After building, type checking now works:
# - IDEs will provide autocomplete
# - mypy/pyright can check your code
# - Better inline documentation
```

**5. Custom Edges (Unchanged)**
Dynamic edge creation via subclassing still works:
```python
class MyEdge(g2opy.VariableVectorXEdge):
    def compute_error(self):
        # Your implementation
        pass

    def linearize_oplus(self):
        # Your Jacobian
        pass
```

## Performance Notes

### Threading

g2o operations that can take significant time now release the Python GIL:
- `optimizer.optimize()` - Main optimization loop
- `optimizer.initialize_optimization()` - Graph initialization
- `optimizer.compute_marginals()` - Covariance computation
- `optimizer.compute_active_errors()` - Error evaluation

This allows other Python threads to run while optimization is in progress.

### Memory Management

The binding uses modern C++ memory management:
- Smart pointers for ownership clarity
- Automatic cleanup of resources
- Minimal copying of Eigen matrices

### Type Registration

All g2o types (100+ in total) are automatically registered when the module loads.
The `Factory` class provides access to this registry for dynamic creation.

## Troubleshooting

### ImportError with type stubs

**Problem**: `ModuleNotFoundError: No module named 'g2opy.g2opy'`

**Solution**: Make sure you're not in a directory with a `g2opy/` subdirectory.
The `.pyi` file should be in the same directory as the compiled `.so` file.

### Optimization not converging

**Tips**:
1. Check that the first vertex is fixed (`v.setFixed(True)`) to remove gauge freedom
2. Verify edge measurement dimensions match edge class
3. Use robust kernels for outliers: `edge.setRobustKernel(g2opy.RobustKernelHuber())`
4. Check information matrix (covariance inverse) is positive-definite

### Type checking errors

**Problem**: mypy reports undefined names

**Solution**: Ensure `g2opy.pyi` is in the same directory as the module and up-to-date

## References

- [g2o Repository](https://github.com/RainerKuemmerle/g2o)
- [g2o Paper](https://ieeexplore.ieee.org/document/5991347)
- [pybind11 Documentation](https://pybind11.readthedocs.io/)
- [Advanced Examples](examples/advanced_examples.py)

## Contributing

Improvements and bug reports are welcome! Please report issues to the
[g2o project](https://github.com/RainerKuemmerle/g2o).

## License

The binding code and Python examples are licensed under the BSD License.
The g2o library itself is licensed under BSD and LGPL (see main repository).
